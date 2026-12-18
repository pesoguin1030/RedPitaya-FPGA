`timescale 1ns/1ps
////////////////////////////////////////////////////////////////////////////////
// Self checking testbench for bcm_top (+ bcm_src_rp scaling).
//
// Time base: SPACING clocks per 250 kHz sample (default 20 to keep the run
// short; the board uses 500, run with -GSPACING=500 for the real ratio). All index / count checks are independent of
// that choice; only the ADC pipeline margin (division latency) is exercised
// with a 25x smaller safety factor than on the board.
//
// Signal model (units: ADC count * 256, "Q8", 1 count = 0.244 mA at 100 mA/V):
//   base 500 mA  = 2050 counts, slow decay,
//   white noise  : 3300 Q8 per 250 kHz sample  (~0.2 mA rms at 1 kHz)
//   injection    : +630 Q8 step (0.6 mA)
////////////////////////////////////////////////////////////////////////////////
module tb_bcm #(parameter int SPACING = 20);
  localparam int CPM = 250 * SPACING;     // clocks per millisecond of sample time
  localparam real MA_PER_Q8 = 0.2441 / 256.0;

  logic clk = 0, rstn = 0;
  always #4 clk = ~clk;

  // ---------------------------------------------------------------- DUT
  logic src_valid = 0;
  logic signed [31:0] src_data = 0;
  logic ext_in = 0;
  logic bwen = 0, bren = 0;
  logic [31:0] baddr = 0, bwdata = 0;
  wire  [31:0] brdata;
  wire         back, berr, irq;
  wire         dbgv;
  wire signed [31:0] dbgd;

  bcm_top #(.DW(32), .AW(12), .R1(10), .R2(25), .R3(1000)) dut (
    .clk(clk), .rstn(rstn),
    .src_valid(src_valid), .src_data(src_data),
    .ext_in(ext_in),
    .bus_wen(bwen), .bus_ren(bren), .bus_addr(baddr), .bus_wdata(bwdata),
    .bus_rdata(brdata), .bus_ack(back), .bus_err(berr),
    .irq_trig(irq), .dbg_v25k(dbgv), .dbg_d25k(dbgd)
  );

  // bcm_src_rp with a small R to check the Q8 scaling
  logic sin_valid = 0;
  logic signed [15:0] sadc = 0;
  wire  sv;
  wire signed [31:0] sd;
  bcm_src_rp #(.R(4), .IN_W(16), .FRAC(8)) u_src_t (
    .clk(clk), .rstn(rstn), .in_valid(sin_valid), .adc_data(sadc),
    .out_valid(sv), .out_data(sd)
  );
  int got_n = 0;
  logic signed [31:0] got_sd = 0;
  always @(posedge clk) if (sv) begin got_sd <= sd; got_n <= got_n + 1; end

  // ------------------------------------------------------ stimulus source
  function automatic real gauss();
    real s;
    s = 0.0;
    for (int i = 0; i < 12; i++) s = s + real'($urandom % 100000) / 100000.0;
    return s - 6.0;
  endfunction

  int  src_cnt = 0;
  longint smp = 0;
  real base_q8   = 2050.0 * 256.0;
  real decay_q8  = -0.058;          // per 250 kHz sample (about -14 uA/ms)
  real step_amp  = 0.0;
  real noise_sig = 0.0;
  longint step_at = 64'h7fff_ffff_ffff;

  always @(posedge clk) begin
    if (!rstn) begin
      src_cnt <= 0; src_valid <= 0; smp <= 0;
    end else if (src_cnt == SPACING-1) begin
      src_cnt   <= 0;
      src_valid <= 1;
      src_data  <= 32'($rtoi(base_q8 + decay_q8 * real'(smp)
                   + ((smp >= step_at) ? step_amp : 0.0)
                   + noise_sig * gauss()));
      smp <= smp + 1;
    end else begin
      src_cnt   <= src_cnt + 1;
      src_valid <= 0;
    end
  end

  // ------------------------------------------------------------ bus tasks
  task automatic bus_write(input [31:0] a, input [31:0] d);
    @(posedge clk); #1; bwen = 1; baddr = a; bwdata = d;
    @(posedge clk); @(posedge clk); #1; bwen = 0;
  endtask

  task automatic bus_read(input [31:0] a, output [31:0] d);
    @(posedge clk); #1; bren = 1; baddr = a;
    @(posedge clk); @(posedge clk); #1; d = brdata; bren = 0;
  endtask

  task automatic wait_ms(input int ms);
    repeat (ms * CPM) @(posedge clk);
  endtask

  int errors = 0;
  task automatic chk(input bit c, input string m);
    if (!c) begin errors++; $display("FAIL: %s", m); end
    else    $display("ok  : %s", m);
  endtask

  // ------------------------------------------------------- register names
  localparam [31:0] A_ID = 32'h00, A_CTRL = 32'h04, A_STAT = 32'h08,
                    A_THR = 32'h0C, A_DEAD = 32'h10, A_PRE = 32'h14,
                    A_POST = 32'h18, A_TS_LO = 32'h1C, A_TTS_LO = 32'h24,
                    A_RDADDR = 32'h38, A_RDNEXT = 32'h40, A_START = 32'h44,
                    A_END = 32'h48, A_VER = 32'h4C, A_SRC = 32'h50,
                    A_EXTCNT = 32'h54, A_TRGCNT = 32'h58;

  logic [31:0] r;
  logic signed [31:0] wave [0:4095];
  int  n_wave;
  logic [31:0] w_start, w_end, w_tts;

  // wait until STATUS.done, max `ms` milliseconds; returns 1 on success
  task automatic wait_done(input int ms, output bit ok);
    ok = 0;
    for (int i = 0; i < ms * 4 && !ok; i++) begin
      repeat (CPM / 4) @(posedge clk);
      bus_read(A_STAT, r);
      if (r[4]) ok = 1;
    end
  endtask

  task automatic read_window();
    bus_read(A_START, w_start);
    bus_read(A_END,   w_end);
    bus_read(A_TTS_LO, w_tts);
    n_wave = int'(w_end - w_start) + 1;
    bus_write(A_RDADDR, {20'd0, w_start[11:0]});
    for (int i = 0; i < n_wave; i++) begin
      bus_read(A_RDNEXT, r);
      wave[i] = r;
    end
  endtask

  task automatic clear_arm();
    bus_write(A_CTRL, 32'h0B);        // enable + arm + clear
  endtask

  // --------------------------------------------------------------- main
  bit ok;
  logic [31:0] ts_a, ts_b, trig_cnt_a;
  real sum_all, base_m, post_m, est, best, score, c1, tot;
  int  loc;
  real cum [0:4096];

  initial begin
    repeat (20) @(posedge clk);
    rstn = 1;
    repeat (20) @(posedge clk);

    // ===== A. bcm_src_rp scaling (Q8) ======================================
    $display("--- A: bcm_src_rp scaling");
    for (int t = 0; t < 4; t++) begin
      int a0, a1, a2, a3, ex, n0;
      case (t)
        0: begin a0=100;   a1=100;   a2=100;   a3=100;   ex=25600;    end
        1: begin a0=100;   a1=101;   a2=100;   a3=101;   ex=25728;    end
        2: begin a0=-7;    a1=-7;    a2=-7;    a3=-7;    ex=-1792;    end
        default: begin a0=-8191; a1=-8191; a2=-8191; a3=-8191; ex=-2096896; end
      endcase
      n0 = got_n;
      for (int k = 0; k < 4; k++) begin
        @(posedge clk); #1;
        sadc = 16'(k==0 ? a0 : k==1 ? a1 : k==2 ? a2 : a3);
        sin_valid = 1;
        @(posedge clk); #1; sin_valid = 0;
      end
      repeat (80) @(posedge clk);
      chk(got_n == n0 + 1 && got_sd == ex,
          $sformatf("src_rp case %0d: got %0d expect %0d", t, got_sd, ex));
    end

    // ===== B. ID / defaults ================================================
    $display("--- B: registers");
    bus_read(A_ID, r);   chk(r == 32'h4243_4D31, "ID = BCM1");
    bus_read(A_VER, r);  chk(r == 32'h0001_0100, "VERSION 1.1");
    bus_read(A_SRC, r);  chk(r[2:0] == 3'b010,   "default SRC = external only");
    bus_read(A_PRE, r);  chk(r == 2000, "default pre 2000");
    bus_read(32'h5C, r); chk(r == 32'hDEAD_BEEF && berr !== 1'bx, "undefined address -> DEADBEEF");

    // ===== C. external trigger capture with 0.6 mA step ====================
    $display("--- C: external trigger, 0.6 mA step, 0.2 mA rms noise");
    noise_sig = 3300.0; step_amp = 630.0;
    bus_write(A_CTRL, 32'h01);                 // enable
    wait_ms(30);
    bus_write(A_CTRL, 32'h03);                 // enable + arm
    wait_ms(12);
    bus_read(A_STAT, r); chk(r[0] == 1 && r[4:1] == 0, "armed, not done");
    begin
      longint smp_ext;
      smp_ext = smp;
      step_at = smp + 500;                     // step 2 ms after the trigger
      ext_in = 1; repeat (400) @(posedge clk); ext_in = 0;
      wait_done(30, ok);
      chk(ok, "done after external trigger");
      read_window();
      chk(n_wave == 4001, $sformatf("window length %0d == 4001", n_wave));
      chk(int'(w_tts) - int'(smp_ext) >= -2 && int'(w_tts) - int'(smp_ext) <= 2,
          $sformatf("trig_ts %0d matches trigger sample %0d", w_tts, smp_ext));
      chk(w_tts - w_start == 2000 && w_end - w_tts == 2000, "pre = post = 2000");
    end
    bus_read(A_EXTCNT, r); chk(r == 1, "EXT_CNT = 1");
    bus_read(A_TRGCNT, r); chk(r == 1, "TRIG_CNT = 1");

    // dump the window in the same format bcm_acq writes (for bcm_analyze.py)
    begin
      integer fd;
      fd = $fopen("cap_tb.csv", "w");
      $fwrite(fd, "# bcm capture\n# unix_time=0\n# trig_ts=%0d\n# start=%0d\n# end=%0d\n",
              w_tts, w_start, w_end);
      $fwrite(fd, "# n=%0d\n# scale_q8=256\n# trig_cnt=1\n# src=2\nidx,q8\n", n_wave);
      for (int i = 0; i < n_wave; i++) $fwrite(fd, "%0d,%0d\n", w_start + i, wave[i]);
      $fclose(fd);
    end

    // analysis of the stored waveform
    cum[0] = 0.0;
    for (int i = 0; i < n_wave; i++) cum[i+1] = cum[i] + real'(wave[i]);
    tot = cum[n_wave];
    best = 0.0; loc = 0;
    for (int k = 100; k < n_wave - 100; k++) begin
      c1 = cum[k];
      score = (tot - c1) / real'(n_wave - k) - c1 / real'(k);
      score = (score < 0 ? -score : score) * $sqrt(real'(k) * real'(n_wave - k) / real'(n_wave));
      if (score > best) begin best = score; loc = k; end
    end
    // robust step estimate: mean of last 1500 minus mean of first 1500
    base_m = (cum[1500] - cum[0]) / 1500.0;
    post_m = (cum[n_wave] - cum[n_wave-1500]) / 1500.0;
    est = post_m - base_m;
    $display("    step estimate %0.1f Q8 = %0.3f mA (true 630 Q8 = %0.3f mA)",
             est, est * MA_PER_Q8, 630.0 * MA_PER_Q8);
    $display("    step location k=%0d (true ~2500)", loc);
    chk(est > 130.0 && est < 1130.0, "step amplitude within +-500 Q8 of 630");
    chk(loc > 2350 && loc < 2650,     "step location within +-150 samples");

    // ===== D. frozen buffer must ignore a second trigger ===================
    $display("--- D: frozen buffer ignores new triggers");
    bus_read(A_TTS_LO, ts_a);
    ext_in = 1; repeat (400) @(posedge clk); ext_in = 0;
    wait_ms(3);
    bus_read(A_TTS_LO, ts_b); chk(ts_a == ts_b, "trig_ts unchanged while frozen");
    bus_read(A_TRGCNT, r);    chk(r == 1, "TRIG_CNT still 1");
    bus_read(A_EXTCNT, r);    chk(r == 2, "EXT_CNT = 2 (edge seen, ignored)");
    bus_read(A_STAT, r);      chk(r[3] == 1 && r[4] == 1, "frozen + done still set");

    // ===== E. CLEAR + ARM, time stamp keeps running, software trigger ======
    $display("--- E: clear/arm, soft trigger");
    bus_read(A_TS_LO, ts_a);
    clear_arm();
    bus_read(A_STAT, r);      chk(r[0] == 1 && r[4:3] == 0, "armed, done/frozen cleared");
    repeat (200) @(posedge clk);
    bus_read(A_TS_LO, ts_b);  chk(ts_b > ts_a, "time stamp not reset by CLEAR");
    bus_read(A_CTRL, r);      chk(r == 1, "CTRL reads back enable only");
    wait_ms(3);
    bus_write(A_CTRL, 32'h05);                 // enable + soft trigger
    wait_done(30, ok);        chk(ok, "done after soft trigger");
    read_window();
    chk(n_wave == 4001, "soft trigger window length 4001");
    bus_read(A_TRGCNT, r);    chk(r == 2, "TRIG_CNT = 2");

    // ===== F. pre/post clamp ===============================================
    $display("--- F: pre/post clamp");
    clear_arm();
    bus_write(A_PRE, 4000); bus_write(A_POST, 4000);
    wait_ms(2);
    bus_write(A_CTRL, 32'h05);
    wait_done(40, ok);        chk(ok, "done with clamped window");
    read_window();
    chk(n_wave == 4096, $sformatf("clamped window length %0d == 4096", n_wave));
    chk(w_end - w_tts == 4000 && w_tts - w_start == 95, "post 4000, pre clamped to 95");
    bus_write(A_PRE, 2000); bus_write(A_POST, 2000);

    // ===== G. threshold trigger (noise free, big step) =====================
    $display("--- G: threshold trigger");
    bus_write(A_CTRL, 32'h00);                 // disable -> IDLE
    noise_sig = 0.0; step_amp = 0.0; step_at = 64'h7fff_ffff_ffff;
    bus_write(A_SRC, 32'h01);                  // threshold only
    bus_write(A_THR, 1000);
    wait_ms(5);
    clear_arm();
    wait_ms(8);                                // lets the 2 "prime" ticks pass
    bus_read(A_TRGCNT, trig_cnt_a);
    bus_read(A_STAT, r);      chk(r[0] == 1, "armed, no false trigger on flat signal");
    begin
      longint s0;
      s0 = smp + 300;
      step_amp = 4000.0; step_at = s0;
      wait_done(30, ok);      chk(ok, "done after threshold trigger");
      bus_read(A_TRGCNT, r);  chk(r == trig_cnt_a + 1, "TRIG_CNT +1");
      bus_read(A_TTS_LO, r);
      chk(int'(r) - int'(s0) >= 0 && int'(r) - int'(s0) <= 600,
          $sformatf("threshold trigger %0d samples after step", int'(r) - int'(s0)));
    end

    // ===== H. falling edge polarity and repeated captures ==================
    $display("--- H: polarity and repeated captures");
    bus_write(A_CTRL, 32'h00);
    bus_write(A_SRC, 32'h06);                  // external, falling edge
    noise_sig = 3300.0; step_amp = 630.0; step_at = 64'h7fff_ffff_ffff;
    wait_ms(3);
    clear_arm();
    wait_ms(2);
    bus_read(A_TRGCNT, trig_cnt_a);
    ext_in = 1; wait_ms(2);                    // rising edge must NOT trigger
    bus_read(A_TRGCNT, r);   chk(r == trig_cnt_a, "rising edge ignored when polarity = falling");
    bus_read(A_STAT, r);     chk(r[5] == 1, "ext level visible in STATUS bit5");
    ext_in = 0;                                // falling edge triggers
    wait_done(30, ok);       chk(ok, "falling edge triggers");
    bus_read(A_TRGCNT, r);   chk(r == trig_cnt_a + 1, "TRIG_CNT +1 on falling edge");

    bus_write(A_SRC, 32'h02);                  // rising edge again
    begin
      logic [31:0] prev_tts, tts_n;
      bus_read(A_TTS_LO, prev_tts);
      for (int it = 0; it < 4; it++) begin
        clear_arm();
        wait_ms(3 + it);
        ext_in = 1; repeat (400) @(posedge clk); ext_in = 0;
        wait_done(30, ok);
        read_window();
        tts_n = w_tts;
        chk(ok && n_wave == 4001 && tts_n - w_start == 2000 && tts_n > prev_tts,
            $sformatf("repeat %0d: done, 4001 samples, trig_ts %0d increasing", it, tts_n));
        prev_tts = tts_n;
      end
    end

    $display("==== %0d error(s)", errors);
    if (errors != 0) $fatal(1, "TESTBENCH FAILED");
    $display("ALL TESTS PASSED");
    $finish;
  end

  initial begin
    #(64'd8_000_000_000);      // generous simulated-time limit
    $fatal(1, "TIMEOUT");
  end
endmodule
