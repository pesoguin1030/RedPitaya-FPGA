////////////////////////////////////////////////////////////////////////////////
// Module: bcm_ring - circular sample buffer with pre/post trigger snapshot
//
// Writes every 250 kHz sample into a power-of-two buffer. On a trigger the
// window [trig_idx - pre, trig_idx + post] is protected: writing continues
// until the post-trigger part is complete, then the buffer freezes and
// `done` is raised. The pre-trigger history is implicitly available because
// the buffer is circular - this is the advantage over the paper's
// "cache raw data after the anomaly" approach.
//
// Memory is inferred as block RAM (simple dual port, one clock):
//   - write has no reset/clear in its condition (required for BRAM inference)
//   - read is synchronous: rd_data is valid ONE clock after rd_addr changes
//
// For a real 20 s window at 250 kHz (20 MB) replace the memory with an AXI4
// master writing into a reserved DDR region; the control logic stays the same.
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

  (* ram_style = "block" *) logic signed [DW-1:0] mem [0:(1<<AW)-1];

  logic [IW-1:0] start_q;
  logic [IW-1:0] end_q;
  logic          cap_q;
  logic          frz_q;
  logic          done_q;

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
      if (trig && !cap_q) begin
        cap_q   <= 1'b1;
        frz_q   <= 1'b0;
        done_q  <= 1'b0;
        start_q <= (trig_idx > cfg_pre) ? (trig_idx - cfg_pre) : {IW{1'b0}};
        end_q   <= trig_idx + cfg_post;
      end

      if (wr_valid && !frz_q) begin
        if (cap_q && (wr_idx == end_q)) begin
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