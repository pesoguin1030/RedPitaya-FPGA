////////////////////////////////////////////////////////////////////////////////
// Module: bcm_ring - circular sample buffer with pre/post trigger snapshot
//
// Writes every 250 kHz sample into a power-of-two buffer. On a trigger the
// window [trig_idx - pre, trig_idx + post] is protected: writing continues
// until the post-trigger part is complete, then the buffer freezes and
// `done` is raised. A frozen buffer ignores further triggers until `clear`,
// so software can read it out safely.
//
// pre / post are clamped in hardware so that pre + post + 1 <= 2**AW:
//   post <= 2**AW - 1, then pre <= 2**AW - 1 - post.
// start_idx / end_idx always show the EFFECTIVE window.
//
// Memory is inferred as block RAM (simple dual port, one clock):
//   - write has no reset/clear in its condition (required for BRAM inference)
//   - read is synchronous: rd_data is valid ONE clock after rd_addr changes
//
// Sample index k lives at address k[AW-1:0]; read start_idx[AW-1:0] first,
// then end_idx - start_idx + 1 consecutive addresses (wraps at 2**AW).
////////////////////////////////////////////////////////////////////////////////

module bcm_ring #(
  parameter int AW = 12,   // address width, depth = 2**AW
  parameter int DW = 32,   // data width
  parameter int IW = 32    // index / time stamp width
)(
  input  logic                  clk,
  input  logic                  rstn,

  input  logic                  clear,

  // write port
  input  logic                  wr_valid,
  input  logic signed [DW-1:0]  wr_data,
  input  logic [IW-1:0]         wr_idx,

  // trigger
  input  logic                  trig,
  input  logic [IW-1:0]         trig_idx,
  input  logic [IW-1:0]         cfg_pre,
  input  logic [IW-1:0]         cfg_post,

  // status
  output logic                  capturing,
  output logic                  frozen,
  output logic                  done,
  output logic [IW-1:0]         start_idx,
  output logic [IW-1:0]         end_idx,

  // read port (synchronous: data valid 1 clock after rd_addr)
  input  logic [AW-1:0]         rd_addr,
  output logic signed [DW-1:0]  rd_data
);

  localparam logic [IW-1:0] MAXW = IW'((1 << AW) - 1);

  (* ram_style = "block" *) logic signed [DW-1:0] mem [0:(1<<AW)-1];

  logic [IW-1:0] start_q;
  logic [IW-1:0] end_q;
  logic          cap_q;
  logic          frz_q;
  logic          done_q;

  // Effective window length (clamped). pre/post are static configuration, so
  // the clamp is computed in a few register stages (timing: a single-cycle
  // clamp + compare + subtract ended in the sync-reset pin of start_q and
  // failed at 125 MHz). The values are valid 3 clocks after a cfg write.
  logic [IW-1:0] post_cq, pre_maxq, pre_cq;
  always_ff @(posedge clk) begin
    post_cq  <= (cfg_post > MAXW) ? MAXW : cfg_post;
    pre_maxq <= MAXW - post_cq;
    pre_cq   <= (cfg_pre > pre_maxq) ? pre_maxq : cfg_pre;
  end

  // start / end index of the window, registered one clock after the trigger
  // (trig_idx is stable from the moment trig is high)
  logic          trig_d;
  logic [IW-1:0] start_calc, end_calc;
  wire  [IW:0]   start_sub = {1'b0, trig_idx} - {1'b0, pre_cq};
  always_ff @(posedge clk) begin
    trig_d     <= trig;
    start_calc <= start_sub[IW] ? {IW{1'b0}} : start_sub[IW-1:0];
    end_calc   <= trig_idx + post_cq;
  end

  // wr_idx has reached or passed end_q (modulo 2**IW)
  wire [IW-1:0] past_end = wr_idx - end_q;

  //---------------------------------------------------------- memory (BRAM)
  always_ff @(posedge clk) begin
    if (wr_valid && !frz_q)
      mem[wr_idx[AW-1:0]] <= wr_data;
    rd_data <= mem[rd_addr];
  end

  //---------------------------------------------------------- control FSM
  always_ff @(posedge clk) begin
    if (!rstn) begin
      cap_q   <= 1'b0;
      frz_q   <= 1'b0;
      done_q  <= 1'b0;
      start_q <= '0;
      end_q   <= '0;
    end else if (clear) begin
      cap_q   <= 1'b0;
      frz_q   <= 1'b0;
      done_q  <= 1'b0;
      start_q <= '0;
      end_q   <= '0;
    end else begin
      // trig_d: start_calc / end_calc were computed from trig_idx last clock
      if (trig_d && !cap_q && !frz_q) begin
        cap_q   <= 1'b1;
        start_q <= start_calc;
        end_q   <= end_calc;
      end

      if (wr_valid && !frz_q) begin
        if (cap_q && !past_end[IW-1]) begin
          cap_q  <= 1'b0;
          frz_q  <= 1'b1;
          done_q <= 1'b1;
        end
      end
    end
  end

  assign capturing = cap_q;
  assign frozen    = frz_q;
  assign done      = done_q;
  assign start_idx = start_q;
  assign end_idx   = end_q;

endmodule : bcm_ring