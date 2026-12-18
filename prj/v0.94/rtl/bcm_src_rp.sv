////////////////////////////////////////////////////////////////////////////////
// Module: bcm_src_rp - Red Pitaya ADC front end adapter
//
// The Red Pitaya 125-14 delivers a 14 bit two's complement sample every
// 125 MHz clock (already converted from offset binary by the top level).
// This adapter box-averages R samples and emits one 32 bit signed sample,
// so the rest of the BCM datapath always sees a uniform 250 kHz stream:
//
//   125 MHz / 500 = 250 kHz
//
// Output format: signed fixed point with FRAC fractional bits,
//   1 ADC count = 2**FRAC output LSB (default 256).
// Thresholds, ring data and 1 kHz / 1 Hz read-back all use this scale.
//
// For the final ADC board this module is replaced by the SPI/parallel
// receiver; bcm_top and everything downstream stay unchanged.
////////////////////////////////////////////////////////////////////////////////

module bcm_src_rp #(
  parameter int R    = 500,   // 125 MHz -> 250 kHz
  parameter int IN_W = 16,    // 14 bit data, 16 bit container
  parameter int FRAC = 8      // fractional bits kept (IN_W + FRAC <= 32)
)(
  input  logic                   clk,
  input  logic                   rstn,
  input  logic                   in_valid,      // every ADC clock
  input  logic signed [IN_W-1:0] adc_data,
  output logic                   out_valid,
  output logic signed [31:0]     out_data
);

  localparam int W = IN_W + FRAC;

  logic                a_valid;
  logic signed [W-1:0] a_data;

  // scale up before averaging so the division keeps the fraction
  wire signed [W-1:0] adc_scaled = W'(adc_data) <<< FRAC;

  bcm_avg #(.IN_W(W), .R(R), .OUT_W(W)) u_box (
    .clk      (clk),
    .rstn     (rstn),
    .in_valid (in_valid),
    .in_data  (adc_scaled),
    .out_valid(a_valid),
    .out_data (a_data)
  );

  assign out_valid = a_valid;
  assign out_data  = 32'(a_data);   // sign extends

endmodule : bcm_src_rp
