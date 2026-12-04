////////////////////////////////////////////////////////////////////////////////
// Module: bcm_avg - block average with rounding (one decimation stage)
//
// Accumulates R consecutive valid samples and outputs the rounded mean.
// Round-to-nearest, symmetric around zero (same result as the original
// combinational "t / RC" with truncation toward zero).
//
// The division is done by a bit-serial restoring divider (timing friendly):
//   latency  : ~ACC_W + 2 clocks after the last sample of a block
//   throughput: one block must finish its division before the next block's
//               last sample arrives. Guaranteed when in_valid is spaced by
//               more than ~(ACC_W+2)/R clocks on average
//               (stage 1: 500 clocks/sample, so always satisfied).
////////////////////////////////////////////////////////////////////////////////

module bcm_avg #(
  parameter int IN_W  = 32,   // input width  (signed)
  parameter int R     = 10,   // decimation ratio (>= 1)
  parameter int OUT_W = 32    // output width (signed)
)(
  input  logic                    clk,
  input  logic                    rstn,      // sync, active low
  input  logic                    in_valid,
  input  logic signed [IN_W-1:0]  in_data,
  output logic                    out_valid,
  output logic signed [OUT_W-1:0] out_data
);

  localparam int CW    = (R <= 1) ? 1 : $clog2(R);
  localparam int ACC_W = IN_W + CW + 2;       // +2 guard bits for rounding

  localparam logic signed [ACC_W-1:0] RC  = ACC_W'(R);
  localparam logic        [ACC_W-1:0] RU  = ACC_W'(R);
  localparam logic signed [ACC_W-1:0] RH  = ACC_W'(R/2);

  logic signed [ACC_W-1:0] acc;
  logic        [CW-1:0]    cnt;

  // sign extend the input to the accumulator width
  wire signed [ACC_W-1:0] in_ext = {{(ACC_W-IN_W){in_data[IN_W-1]}}, in_data};

  // divider state
  logic signed [ACC_W-1:0] sum_r;
  logic                    pend;       // sum_r holds a finished block
  logic                    busy;
  logic                    neg;
  logic        [ACC_W-1:0] num_sh, quo, rem;
  logic        [7:0]       bitcnt;

  // temporaries (blocking, used inside always_ff only)
  logic signed [ACC_W-1:0] t;
  logic        [ACC_W-1:0] rem_n, quo_n;
  logic        [ACC_W-1:0] q_final;

  always_ff @(posedge clk) begin
    if (!rstn) begin
      acc       <= '0;
      cnt       <= '0;
      out_valid <= 1'b0;
      out_data  <= '0;
      pend      <= 1'b0;
      busy      <= 1'b0;
      sum_r     <= '0;
      neg       <= 1'b0;
      num_sh    <= '0;
      quo       <= '0;
      rem       <= '0;
      bitcnt    <= '0;
    end else begin
      out_valid <= 1'b0;
      pend      <= 1'b0;

      //------------------------------------------------ accumulate
      if (in_valid) begin
        if (R == 1) begin
          out_data  <= in_data;
          out_valid <= 1'b1;
        end else if (cnt == CW'(R-1)) begin
          sum_r <= acc + in_ext;
          pend  <= 1'b1;
          acc   <= '0;
          cnt   <= '0;
        end else begin
          acc <= acc + in_ext;
          cnt <= cnt + 1'b1;
        end
      end

      //------------------------------------------------ start division
      if (pend) begin
        if (sum_r >= 0) t = sum_r + RH;
        else            t = sum_r - RH;
        neg    <= t[ACC_W-1];
        num_sh <= t[ACC_W-1] ? (~t + 1'b1) : t;   // |t|
        quo    <= '0;
        rem    <= '0;
        bitcnt <= '0;
        busy   <= 1'b1;
      end

      //------------------------------------------------ restoring divide
      if (busy) begin
        rem_n = {rem[ACC_W-2:0], num_sh[ACC_W-1]};
        if (rem_n >= RU) begin
          rem_n = rem_n - RU;
          quo_n = {quo[ACC_W-2:0], 1'b1};
        end else begin
          quo_n = {quo[ACC_W-2:0], 1'b0};
        end
        rem    <= rem_n;
        quo    <= quo_n;
        num_sh <= {num_sh[ACC_W-2:0], 1'b0};
        bitcnt <= bitcnt + 1'b1;

        if (bitcnt == 8'(ACC_W-1)) begin
          busy      <= 1'b0;
          q_final    = neg ? (~quo_n + 1'b1) : quo_n;
          out_data  <= q_final[OUT_W-1:0];
          out_valid <= 1'b1;
        end
      end
    end
  end

endmodule : bcm_avg