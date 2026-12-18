////////////////////////////////////////////////////////////////////////////////
// Module: bcm_ext - external trigger input (EVR / kicker / e-gun trigger)
//
// The input is asynchronous to the 125 MHz clock: it goes through a 2-flop
// synchronizer, then an edge detector produces a ONE clock pulse.
//
//   cfg_pol = 0 : trigger on the rising  edge of ext_in
//   cfg_pol = 1 : trigger on the falling edge of ext_in
//
// `level` is the synchronized raw input, readable by software for debugging
// (it shows whether the signal reaches the FPGA at all, and its polarity).
//
// NOTE: Red Pitaya GPIO is 3.3 V only. A 5 V EVR / TTL signal must go through
// a level shifter or a divider before it reaches the pin.
////////////////////////////////////////////////////////////////////////////////

module bcm_ext (
  input  logic clk,
  input  logic rstn,
  input  logic ext_in,      // asynchronous input
  input  logic cfg_pol,     // 0: rising edge, 1: falling edge
  output logic pulse,       // 1 clock pulse on the selected edge
  output logic level        // synchronized raw level
);

  (* ASYNC_REG = "TRUE" *) logic s0, s1;
  logic s2;

  always_ff @(posedge clk) begin
    if (!rstn) begin
      s0 <= 1'b0;
      s1 <= 1'b0;
      s2 <= 1'b0;
    end else begin
      s0 <= ext_in;
      s1 <= s0;
      s2 <= s1;
    end
  end

  assign level = s1;
  assign pulse = cfg_pol ? (~s1 &  s2) : (s1 & ~s2);

endmodule : bcm_ext
