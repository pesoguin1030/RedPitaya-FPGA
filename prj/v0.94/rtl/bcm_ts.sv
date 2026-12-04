////////////////////////////////////////////////////////////////////////////////
// Module: bcm_ts - sample time stamp
//
// Free running 64-bit counter, incremented once per accepted sample.
// The value presented while `valid` is high is the index of that very
// sample (0 based), so downstream logic can tag data with an exact,
// monotonic time axis: t = index / fs.
//
// 250 kHz -> 2^64 / 250e3 = 2.3e12 s  (~74000 years), no wrap in practice.
////////////////////////////////////////////////////////////////////////////////

module bcm_ts #(
  parameter int W = 64
)(
  input  logic         clk,
  input  logic         rstn,
  input  logic         clear,   // synchronous clear
  input  logic         valid,
  output logic [W-1:0] ts
);

  always_ff @(posedge clk) begin
    if (!rstn)      ts <= '0;
    else if (clear) ts <= '0;
    else if (valid) ts <= ts + 1'b1;
  end

endmodule : bcm_ts
