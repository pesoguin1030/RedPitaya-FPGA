////////////////////////////////////////////////////////////////////////////////
// Module: bcm_trigger - injection / beam-loss trigger detector
//
// Mirrors step (2) of Fig.12 in the paper:
//   * 2-deep shift register  ->  dI = I(n) - I(n-2)
//   * |dI| compared against a programmable threshold
//   * after a trigger a programmable lock-out (the paper uses 30 ms)
//
// The detector runs on the 1 kHz stream (4 uA rms), so the threshold is
// comfortably above the noise floor; a 0.6 mA injection step is ~150 sigma.
//
// Outputs a single cycle pulse plus the time stamp of the trigger event.
// The pre/post capture window is handled by bcm_ring, not here.
//
// Timing: the datapath is split into 3 register stages (125 MHz closure):
//   stage 0 : shift register, subtraction          -> diff_q   (v1)
//   stage 1 : absolute value + threshold compare   -> exceed_q (v2)
//   stage 2 : state machine / trigger / time stamp
// The trigger therefore appears 2 clocks later than the unpipelined version
// (16 ns, irrelevant for a 1 kHz stream).
////////////////////////////////////////////////////////////////////////////////

module bcm_trigger #(
  parameter int DW = 32
)(
  input  logic                  clk,
  input  logic                  rstn,

  // configuration
  input  logic                  cfg_en,      // level: detector enabled
  input  logic                  cfg_arm,     // pulse: arm / re-arm
  input  logic signed [DW-1:0]  cfg_thresh,  // |dI| threshold (magnitude)
  input  logic [15:0]           cfg_dead,    // lock-out in 1 kHz ticks

  // data stream (1 kHz)
  input  logic                  in_valid,
  input  logic signed [DW-1:0]  in_data,
  input  logic [63:0]           ts,

  // software trigger
  input  logic                  soft_trig,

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
  always @* begin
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
  // state machine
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
              if (prime < 2'd2) begin
                prime <= prime + 1'b1;
              end else if (soft_trig || exceed_q) begin
                trig     <= 1'b1;
                trig_ts  <= ts;
                state    <= S_LOCK;
                dead_cnt <= cfg_dead;
              end
            end
            S_LOCK: begin
              if (dead_cnt == 0) state <= S_ARMED;
              else               dead_cnt <= dead_cnt - 1'b1;
            end
            default: state <= S_IDLE;
          endcase
        end else if (soft_trig) begin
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