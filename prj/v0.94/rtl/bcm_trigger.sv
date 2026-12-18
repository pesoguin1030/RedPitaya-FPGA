////////////////////////////////////////////////////////////////////////////////
// Module: bcm_trigger - trigger source selector and injection detector
//
// Three trigger sources, all accepted ONLY in state ARMED and only while the
// ring buffer is not busy (capturing / frozen), so trig_ts always belongs to
// the snapshot that is really stored:
//
//   threshold : |I(n) - I(n-2)| > cfg_thresh on the 1 kHz stream
//               (Fig.12 step (2) of the paper), enabled by cfg_src[0]
//   external  : one clock pulse from bcm_ext (EVR trigger), cfg_src[1]
//   software  : cfg_soft pulse from the CTRL register (always enabled)
//
// Threshold units: ADC counts * 2**FRAC of bcm_src_rp (default 256 / count).
//
// After a trigger the state machine locks out for cfg_dead 1 kHz ticks
// (31 ms for the default of 30), then returns to ARMED by itself.
//
// Timing: the threshold datapath is split into 3 register stages
//   stage 0 : shift register, subtraction          -> diff_q   (v1)
//   stage 1 : absolute value + threshold compare   -> exceed_q (v2)
//   stage 2 : state machine / trigger / time stamp
// The external and software triggers bypass stage 0/1 (no 1 kHz latency).
////////////////////////////////////////////////////////////////////////////////

module bcm_trigger #(
  parameter int DW = 32
)(
  input  logic                  clk,
  input  logic                  rstn,

  // configuration
  input  logic                  cfg_en,      // level: detector enabled
  input  logic                  cfg_arm,     // pulse: arm / re-arm
  input  logic [1:0]            cfg_src,     // [0] threshold, [1] external
  input  logic signed [DW-1:0]  cfg_thresh,  // |dI| threshold (magnitude)
  input  logic [15:0]           cfg_dead,    // lock-out in 1 kHz ticks

  // data stream (1 kHz)
  input  logic                  in_valid,
  input  logic signed [DW-1:0]  in_data,
  input  logic [63:0]           ts,

  // other trigger sources
  input  logic                  soft_trig,   // pulse
  input  logic                  ext_trig,    // pulse, already synchronized

  // ring buffer busy (capturing or frozen): ignore triggers
  input  logic                  busy,

  // outputs
  output logic                  trig,        // 1 cycle pulse
  output logic [63:0]           trig_ts,
  output logic                  armed,
  output logic                  locked
);

  localparam logic [1:0] S_IDLE  = 2'd0;
  localparam logic [1:0] S_ARMED = 2'd1;
  localparam logic [1:0] S_LOCK  = 2'd2;

  logic        [1:0]  state;
  logic        [1:0]  prime;       // ignore the first 2 samples after arming
  logic signed [DW-1:0] d1, d2;
  logic        [15:0]   dead_cnt;

  // pipeline registers
  logic signed [DW:0]   diff_q;    // I(n) - I(n-2), one extra bit
  logic                 v1;        // diff_q valid
  logic                 exceed_q;  // |diff_q| > threshold
  logic                 v2;        // exceed_q valid

  //---------------------------------------------------------- stage 0
  // shift register + subtraction
  always_ff @(posedge clk) begin
    if (!rstn) begin
      d1     <= '0;
      d2     <= '0;
      diff_q <= '0;
      v1     <= 1'b0;
    end else begin
      v1 <= 1'b0;
      if (in_valid && cfg_en && !cfg_arm) begin
        d1     <= in_data;
        d2     <= d1;
        diff_q <= $signed({in_data[DW-1], in_data}) - $signed({d2[DW-1], d2});
        v1     <= 1'b1;
      end
    end
  end

  //---------------------------------------------------------- stage 1
  // absolute value + compare
  logic [DW:0] adiff;
  always_comb begin
    if (diff_q < 0) adiff = -diff_q;
    else            adiff =  diff_q;
  end

  always_ff @(posedge clk) begin
    if (!rstn) begin
      exceed_q <= 1'b0;
      v2       <= 1'b0;
    end else begin
      v2 <= v1 && cfg_en && !cfg_arm;
      if (v1) exceed_q <= (adiff > {1'b0, cfg_thresh});
    end
  end

  //---------------------------------------------------------- stage 2
  // trigger conditions (all require ARMED and a free ring buffer)
  wire ok       = (state == S_ARMED) && !busy;
  wire fire_thr = ok && v2 && cfg_src[0] && (prime == 2'd2) && exceed_q;
  wire fire_ext = ok && ext_trig && cfg_src[1];
  wire fire_sw  = ok && soft_trig;
  wire fire     = fire_thr | fire_ext | fire_sw;

  always_ff @(posedge clk) begin
    if (!rstn) begin
      state    <= S_IDLE;
      prime    <= 2'd0;
      dead_cnt <= '0;
      trig     <= 1'b0;
      trig_ts  <= '0;
    end else begin
      trig <= 1'b0;

      if (!cfg_en) begin
        state <= S_IDLE;
        prime <= 2'd0;
      end else if (cfg_arm) begin
        state    <= S_ARMED;
        prime    <= 2'd0;
        dead_cnt <= '0;
      end else begin
        if (v2) begin
          case (state)
            S_ARMED: begin
              if (prime < 2'd2) prime <= prime + 1'b1;
            end
            S_LOCK: begin
              if (dead_cnt == 0) state <= S_ARMED;
              else               dead_cnt <= dead_cnt - 1'b1;
            end
            default: state <= S_IDLE;
          endcase
        end

        // a trigger wins over the bookkeeping above (it needs state ARMED,
        // so it can never collide with the S_LOCK branch)
        if (fire) begin
          trig     <= 1'b1;
          trig_ts  <= ts;
          state    <= S_LOCK;
          dead_cnt <= cfg_dead;
        end
      end
    end
  end

  assign armed  = (state == S_ARMED);
  assign locked = (state == S_LOCK);

endmodule : bcm_trigger
