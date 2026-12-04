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
// For the final LTC2500-32 board this module is replaced by the SPI/parallel
// receiver; bcm_top and everything downstream stay unchanged.
////////////////////////////////////////////////////////////////////////////////

module bcm_src_rp #(
  parameter int R    = 500,   // 125 MHz -> 250 kHz
  parameter int IN_W = 16     // 14 bit data, 16 bit container
)(
  input  logic                   clk,
  input  logic                   rstn,
  input  logic                   in_valid,      // every ADC clock
  input  logic signed [IN_W-1:0] adc_data,
  output logic                   out_valid,
  output logic signed [31:0]     out_data
);

  logic                   a_valid;
  logic signed [IN_W-1:0] a_data;

  bcm_avg #(.IN_W(IN_W), .R(R), .OUT_W(IN_W)) u_box (
    .clk      (clk),
    .rstn     (rstn),
    .in_valid (in_valid),
    .in_data  (adc_data),
    .out_valid(a_valid),
    .out_data (a_data)
  );

  assign out_valid = a_valid;
  assign out_data  = {{(32-IN_W){a_data[IN_W-1]}}, a_data};

endmodule : bcm_src_rp
