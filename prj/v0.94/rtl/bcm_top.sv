////////////////////////////////////////////////////////////////////////////////
// Module: bcm_top - beam current monitor datapath
//
//   src (250 kHz) --> ts --> ring buffer (pre/post snapshot)
//                 \--> decim chain --> 1 kHz --> trigger (threshold)
//                                   \--> 1 Hz
//                                   \--> register file (status / readout)
//   ext_in (EVR) --> bcm_ext --> trigger (external)
//
// The ARM (PS) is expected to do the log / division / exponential fit; this
// module only produces deterministic, time stamped data.
//
// Sample values are signed fixed point: 1 ADC count = 2**FRAC (bcm_src_rp).
////////////////////////////////////////////////////////////////////////////////

module bcm_top #(
  parameter int DW = 32,
  parameter int AW = 12,      // ring depth = 2**AW samples
  parameter int R1 = 10,      // 250k -> 25k
  parameter int R2 = 25,      // 25k  -> 1k
  parameter int R3 = 1000     // 1k   -> 1 Hz
)(
  input  logic        clk,
  input  logic        rstn,

  // sample input, one valid per sample (250 kHz nominal)
  input  logic        src_valid,
  input  logic signed [DW-1:0] src_data,

  // external trigger (asynchronous, 3.3 V logic level)
  input  logic        ext_in,

  // system bus
  input  logic        bus_wen,
  input  logic        bus_ren,
  input  logic [31:0] bus_addr,
  input  logic [31:0] bus_wdata,
  output logic [31:0] bus_rdata,
  output logic        bus_ack,
  output logic        bus_err,

  // interrupt / trigger pulse
  output logic        irq_trig,

  // debug taps (ILA / simulation)
  output logic                 dbg_v25k,
  output logic signed [DW-1:0] dbg_d25k
);

  //---------------------------------------------------- shared declarations
  logic [63:0] ts;

  logic                v1k,  v1hz;
  logic signed [DW-1:0] d1k, d1hz;
  logic signed [DW-1:0] last_1k, last_1hz;

  logic cfg_en, cfg_arm, cfg_soft, cfg_clear, cfg_tsclr, cfg_ext_pol;
  logic [1:0] cfg_src;
  logic signed [31:0] cfg_thresh;
  logic [15:0] cfg_dead;
  logic [31:0] cfg_pre, cfg_post;
  logic [AW-1:0] rd_addr;

  logic        trig;
  logic [63:0] trig_ts;
  logic        armed, locked;

  logic        ext_pulse, ext_level;
  logic [31:0] ext_cnt, trig_cnt;

  logic        capturing, frozen, done;
  logic [31:0] start_idx, end_idx;
  logic signed [DW-1:0] ring_rd_data;

  //------------------------------------------------------------ time stamp
  // The ring CLEAR does NOT reset the time stamp, so the time axis stays
  // continuous over many captures. Use CTRL bit5 to zero it explicitly.
  bcm_ts #(.W(64)) u_ts (
    .clk   (clk),
    .rstn  (rstn),
    .clear (cfg_tsclr),
    .valid (src_valid),
    .ts    (ts)
  );

  //------------------------------------------------------------ decimation
  bcm_decim_chain #(.IN_W(DW), .R1(R1), .R2(R2), .R3(R3)) u_chain (
    .clk     (clk),
    .rstn    (rstn),
    .in_valid(src_valid),
    .in_data (src_data),
    .v25k    (dbg_v25k),
    .d25k    (dbg_d25k),
    .v1k     (v1k),
    .d1k     (d1k),
    .v1hz    (v1hz),
    .d1hz    (d1hz)
  );

  // stable read-back of the last averaged values
  always_ff @(posedge clk) begin
    if (!rstn) begin
      last_1k  <= '0;
      last_1hz <= '0;
    end else begin
      if (v1k)  last_1k  <= d1k;
      if (v1hz) last_1hz <= d1hz;
    end
  end

  //------------------------------------------------------------ ext. trigger
  bcm_ext u_ext (
    .clk    (clk),
    .rstn   (rstn),
    .ext_in (ext_in),
    .cfg_pol(cfg_ext_pol),
    .pulse  (ext_pulse),
    .level  (ext_level)
  );

  always_ff @(posedge clk) begin
    if (!rstn) begin
      ext_cnt  <= '0;
      trig_cnt <= '0;
    end else begin
      if (ext_pulse) ext_cnt  <= ext_cnt  + 1'b1;
      if (trig)      trig_cnt <= trig_cnt + 1'b1;
    end
  end

  //------------------------------------------------------------ trigger
  bcm_trigger #(.DW(DW)) u_trg (
    .clk       (clk),
    .rstn      (rstn),
    .cfg_en    (cfg_en),
    .cfg_arm   (cfg_arm),
    .cfg_src   (cfg_src),
    .cfg_thresh(cfg_thresh),
    .cfg_dead  (cfg_dead),
    .in_valid  (v1k),
    .in_data   (d1k),
    .ts        (ts),
    .soft_trig (cfg_soft),
    .ext_trig  (ext_pulse),
    .busy      (capturing | frozen),
    .trig      (trig),
    .trig_ts   (trig_ts),
    .armed     (armed),
    .locked    (locked)
  );

  assign irq_trig = trig;

  //------------------------------------------------------------ ring buffer
  bcm_ring #(.AW(AW), .DW(DW), .IW(32)) u_ring (
    .clk      (clk),
    .rstn     (rstn),
    .clear    (cfg_clear),
    .wr_valid (src_valid),
    .wr_data  (src_data),
    .wr_idx   (ts[31:0]),
    .trig     (trig),
    .trig_idx (trig_ts[31:0]),
    .cfg_pre  (cfg_pre),
    .cfg_post (cfg_post),
    .capturing(capturing),
    .frozen   (frozen),
    .done     (done),
    .start_idx(start_idx),
    .end_idx  (end_idx),
    .rd_addr  (rd_addr),
    .rd_data  (ring_rd_data)
  );

  //------------------------------------------------------------ registers
  bcm_regs #(.AW(AW), .IW(32)) u_regs (
    .clk         (clk),
    .rstn        (rstn),
    .bus_wen     (bus_wen),
    .bus_ren     (bus_ren),
    .bus_addr    (bus_addr),
    .bus_wdata   (bus_wdata),
    .bus_rdata   (bus_rdata),
    .bus_ack     (bus_ack),
    .bus_err     (bus_err),
    .cfg_en      (cfg_en),
    .cfg_arm     (cfg_arm),
    .cfg_soft    (cfg_soft),
    .cfg_clear   (cfg_clear),
    .cfg_tsclr   (cfg_tsclr),
    .cfg_src     (cfg_src),
    .cfg_ext_pol (cfg_ext_pol),
    .cfg_thresh  (cfg_thresh),
    .cfg_dead    (cfg_dead),
    .cfg_pre     (cfg_pre),
    .cfg_post    (cfg_post),
    .rd_addr     (rd_addr),
    .st_armed    (armed),
    .st_locked   (locked),
    .st_capture  (capturing),
    .st_frozen   (frozen),
    .st_done     (done),
    .st_ext_level(ext_level),
    .ts          (ts),
    .trig_ts     (trig_ts),
    .wr_idx      (ts[31:0]),
    .last_1k     (last_1k),
    .last_1hz    (last_1hz),
    .start_idx   (start_idx),
    .end_idx     (end_idx),
    .ext_cnt     (ext_cnt),
    .trig_cnt    (trig_cnt),
    .ring_rd_data(ring_rd_data)
  );

endmodule : bcm_top
