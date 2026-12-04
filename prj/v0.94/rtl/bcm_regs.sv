////////////////////////////////////////////////////////////////////////////////
// Module: bcm_regs - register file for the beam current monitor
//
// Bus protocol as seen through sys_bus_cdc: ren/wen are held for TWO clocks
// (until the slave's ack is seen), so every access is qualified with
//   rd_go = ren & ~ack,  wr_go = wen & ~ack
// which keeps only the first clock. ack is then a single-clock pulse and
// side effects (RD_NEXT auto increment, ARM/CLEAR pulses) happen exactly once.
//
//   write: wen=1, addr, wdata          -> ack one cycle later
//   read : ren=1, addr                 -> rdata valid with ack one cycle later
//
// The register map is documented in doc/registers.md.
////////////////////////////////////////////////////////////////////////////////

/* verilator lint_off UNUSEDSIGNAL */   // bus_addr is word aligned, only [7:2] used

module bcm_regs #(
  parameter int AW = 12,   // ring address width
  parameter int IW = 32    // index width
)(
  input  logic        clk,
  input  logic        rstn,

  // system bus (plain signals, wire to sys_bus_if at the top level)
  input  logic        bus_wen,
  input  logic        bus_ren,
  input  logic [31:0] bus_addr,
  input  logic [31:0] bus_wdata,
  output logic [31:0] bus_rdata,
  output logic        bus_ack,
  output logic        bus_err,

  // configuration out
  output logic        cfg_en,
  output logic        cfg_arm,      // 1 cycle pulse
  output logic        cfg_soft,     // 1 cycle pulse
  output logic        cfg_clear,    // 1 cycle pulse
  output logic signed [31:0] cfg_thresh,
  output logic [15:0] cfg_dead,
  output logic [IW-1:0] cfg_pre,
  output logic [IW-1:0] cfg_post,
  output logic [AW-1:0] rd_addr,

  // status in
  input  logic        st_armed,
  input  logic        st_locked,
  input  logic        st_capture,
  input  logic        st_frozen,
  input  logic        st_done,
  input  logic [63:0] ts,
  input  logic [63:0] trig_ts,
  input  logic [IW-1:0] wr_idx,
  input  logic signed [31:0] last_1k,
  input  logic signed [31:0] last_1hz,
  input  logic [IW-1:0] start_idx,
  input  logic [IW-1:0] end_idx,
  input  logic signed [31:0] ring_rd_data
);

  localparam logic [31:0] ID = 32'h4243_4D31;   // "BCM1"

  logic [31:0] ctrl;

  assign cfg_en = ctrl[0];

  // first clock of an access only
  wire rd_go = bus_ren & ~bus_ack;
  wire wr_go = bus_wen & ~bus_ack;

  always_ff @(posedge clk) begin
    if (!rstn) begin
      bus_ack    <= 1'b0;
      bus_err    <= 1'b0;
      bus_rdata  <= '0;
      ctrl       <= '0;
      cfg_arm    <= 1'b0;
      cfg_soft   <= 1'b0;
      cfg_clear  <= 1'b0;
      cfg_thresh <= 32'sd1000;
      cfg_dead   <= 16'd30;
      cfg_pre    <= 'd1000;
      cfg_post   <= 'd2000;
      rd_addr    <= '0;
    end else begin
      bus_ack   <= wr_go | rd_go;
      bus_err   <= 1'b0;
      cfg_arm   <= 1'b0;
      cfg_soft  <= 1'b0;
      cfg_clear <= 1'b0;

      //--------------------------------------------------------- writes
      if (wr_go) begin
        case (bus_addr[7:2])
          6'h01: begin                       // CTRL
            ctrl <= bus_wdata;
            if (bus_wdata[1]) cfg_arm   <= 1'b1;
            if (bus_wdata[2]) cfg_soft  <= 1'b1;
            if (bus_wdata[3]) cfg_clear <= 1'b1;
            if (bus_wdata[4]) rd_addr   <= '0;
          end
          6'h03: cfg_thresh <= $signed(bus_wdata);
          6'h04: cfg_dead   <= bus_wdata[15:0];
          6'h05: cfg_pre    <= bus_wdata[IW-1:0];
          6'h06: cfg_post   <= bus_wdata[IW-1:0];
          6'h0E: rd_addr    <= bus_wdata[AW-1:0];
          default: ;
        endcase
      end

      //---------------------------------------------------------- reads
      if (rd_go) begin
        case (bus_addr[7:2])
          6'h00: bus_rdata <= ID;
          6'h01: bus_rdata <= ctrl;
          6'h02: bus_rdata <= {27'd0, st_done, st_frozen, st_capture, st_locked, st_armed};
          6'h03: bus_rdata <= cfg_thresh;
          6'h04: bus_rdata <= {16'd0, cfg_dead};
          6'h05: bus_rdata <= cfg_pre;
          6'h06: bus_rdata <= cfg_post;
          6'h07: bus_rdata <= ts[31:0];
          6'h08: bus_rdata <= ts[63:32];
          6'h09: bus_rdata <= trig_ts[31:0];
          6'h0A: bus_rdata <= trig_ts[63:32];
          6'h0B: bus_rdata <= wr_idx;
          6'h0C: bus_rdata <= last_1k;
          6'h0D: bus_rdata <= last_1hz;
          6'h0E: bus_rdata <= {{(32-AW){1'b0}}, rd_addr};
          6'h0F: bus_rdata <= ring_rd_data;
          6'h10: begin                       // RD_NEXT: read + auto increment
                   bus_rdata <= ring_rd_data;
                   rd_addr   <= rd_addr + 1'b1;
                 end
          6'h11: bus_rdata <= start_idx;
          6'h12: bus_rdata <= end_idx;
          6'h13: bus_rdata <= 32'h0001_0000;  // version 1.0
          default: begin
                   bus_rdata <= 32'hDEAD_BEEF;
                   bus_err   <= 1'b1;
                 end
        endcase
      end
    end
  end

endmodule : bcm_regs

/* verilator lint_on UNUSEDSIGNAL */