////////////////////////////////////////////////////////////////////////////////
// Module: bcm_decim_chain - three-rate decimation chain
//
//  src (250 kHz nominal)  --R1--> 25 kHz  --R2--> 1 kHz  --R3--> 1 Hz
//
// The intermediate 25 kHz tap is only a debug aid; the two outputs of
// interest are the 1 kHz stream (trigger / lifetime / EPICS waveform) and
// the 1 Hz stream (display / archive).
//
// Using a chain of box averages instead of one giant average keeps every
// accumulator small and gives intermediate rates. NOTE: cascaded
// NON-overlapping block averages are equivalent to ONE big boxcar average
// (1 kHz output = 250-sample boxcar, ~13 dB first side lobe), not a CIC^2.
////////////////////////////////////////////////////////////////////////////////

module bcm_decim_chain #(
  parameter int IN_W = 32,
  parameter int R1   = 10,
  parameter int R2   = 25,
  parameter int R3   = 1000
)(
  input  logic                   clk,
  input  logic                   rstn,
  input  logic                   in_valid,
  input  logic signed [IN_W-1:0] in_data,

  output logic                   v25k,
  output logic signed [IN_W-1:0] d25k,

  output logic                   v1k,
  output logic signed [IN_W-1:0] d1k,

  output logic                   v1hz,
  output logic signed [IN_W-1:0] d1hz
);

  bcm_avg #(.IN_W(IN_W), .R(R1), .OUT_W(IN_W)) u_r1 (
    .clk      (clk),
    .rstn     (rstn),
    .in_valid (in_valid),
    .in_data  (in_data),
    .out_valid(v25k),
    .out_data (d25k)
  );

  bcm_avg #(.IN_W(IN_W), .R(R2), .OUT_W(IN_W)) u_r2 (
    .clk      (clk),
    .rstn     (rstn),
    .in_valid (v25k),
    .in_data  (d25k),
    .out_valid(v1k),
    .out_data (d1k)
  );

  bcm_avg #(.IN_W(IN_W), .R(R3), .OUT_W(IN_W)) u_r3 (
    .clk      (clk),
    .rstn     (rstn),
    .in_valid (v1k),
    .in_data  (d1k),
    .out_valid(v1hz),
    .out_data (d1hz)
  );

endmodule : bcm_decim_chain
