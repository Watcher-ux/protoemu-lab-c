// Pure-Verilog self-checking testbench for the protoemu cluster RTL.
// Three engines on one wired bus with pull-ups; the testbench can also pull
// lanes low itself (ext_pull) to act as an independent reference device.
// Programs come from the assembler as programs/*.mem (asm/gen_mem.py).
// Any failed check prints FAIL and stops with $fatal (non-zero exit); a clean
// run ends with "SELFCHECK PASS".   Run: cd test && make selfcheck
//
// Checks (plan.mmd step B7 "round-trip tests", B8 groundwork, checklist 1, 5, 8):
//   round trips   UART / SPI full duplex / I2C with A, B and MON, fixed and random data and periods
//   reference     an independent UART talker in this file, with +-2.5% bit-length error
//   broken waves  bad stop bit (flagged at the stop row, then recovers), start glitch,
//                 SPI clock stopped (watchdog), SPI CS released mid-byte, I2C with no target
//   roles         a MON engine never drives a pin; no push-pull contention ever
//   detector      one shared image, three MON engines at three baud guesses: only the right one scores
//   lemma         every single-row lane-op/owner combination: owner drives, others check, no errors
//                 at P >= 4; fails at P = 3 (the documented minimum)
//   lab-b         N14: obs=track keeps a listener locked on a long stream at +-4% clock mismatch,
//                 fixed timing does not
//   lab-c         readback: arbitration, clock stretching, readback lemma (also with every lane inverted)
//   N17 (lab-c)   bridge: engine e's RX bytes go straight into engine e+1's TX FIFO, so the chip
//                 translates protocols with no host in the loop: UART in -> SPI out (checked by a
//                 MON engine and the pin sniffer, also with a 3x slower output), UART -> UART at
//                 another speed checked by a third engine (plan C1, strategy #11; checklist 4, 5)
//   SRAM (lab-c)  every engine fetches from the IHP RM_IHPSG13_1P_256x48 behavioural model; a twin
//                 cluster with the old flip-flop memory runs in lockstep and every output is compared
//                 on every clock edge of every test (plan B5/D1: same rows, same cycles, FL = 2)
//   idea 1        N14 obs=track and N16 NRZI lanes, ported from lab-b (Dec 17): long stream at +-4%,
//                 USB-shaped NRZI pair both ways and against an independent reference talker
//   idea 2        several listeners: an unknown UART baud found by 3 listeners at 3 guesses plus the
//                 edge probe; UART vs SPI vs I2C told apart by 3 listeners running different protocols
//   idea 3        interposer: engine 0 listens, the bridge edits matching bytes, engine 1 re-sends
//   N15           lane polarity: SPI modes 0-3 from two programs (CPOL = SCK polarity bit), checked
//                 by an independent sniffer that decodes the pins per the SPI mode definition and by
//                 an independent reference SPI controller in every mode (plan B6, B7; checklist 1, 5)
`default_nettype none
`timescale 1ns / 1ps

module tb_selfcheck;
`include "programs/programs.vh"
    localparam NL   = NLANES;
    localparam NENG = 4;               // engine 3 is parked (run_mask) in the older tests
`ifdef LAB_C
    localparam FL = 2;               // private memory per engine
`else
    localparam FL = NENG + 1;        // shared memory, fixed turns
`endif

    reg clk = 0, rst_n = 0, run = 0;
    reg [NENG-1:0] run_mask = 4'b0111;  // engines that start when run goes high
    always #5 clk = ~clk;

    reg [1:0]  role [0:NENG-1];
    reg [7:0]  ev   [0:NENG-1];
    reg [15:0] p0e  [0:NENG-1];
    reg [15:0] wdt;
    reg [NL-1:0] od;
    reg [NL-1:0] inv = 0;            // N15 lane polarity, all engines
    // N17 bridge tests: per-engine bit order, entry row and lane shift (engine
    // lane i sits on bus lane (i + shift) mod NL, standing in for the top's pin map)
    reg [NENG-1:0]   bridge = 0;
    reg              edit_en = 0;      // idea 3 edit rule on the bridge
    reg [7:0]        edit_m = 0, edit_k = 0, edit_r = 0;
    reg [NENG*NL-1:0] nrzi_v = 0;      // N16 NRZI lane masks, all engines
    reg              per_eng = 0;    // 1 = use lse/ent below instead of lsb / entry 0
    reg [NENG-1:0]   lse = 0;
    reg [8*NENG-1:0] ent = 0;
    reg [3*NENG-1:0] lshp = 0;
    function [NL-1:0] rotl(input [NL-1:0] v, input [2:0] sh);
        rotl = (sh == 0) ? v : ((v << sh) | (v >> (NL - sh)));
    endfunction
    function [NL-1:0] rotr(input [NL-1:0] v, input [2:0] sh);
        rotr = (sh == 0) ? v : ((v >> sh) | (v << (NL - sh)));
    endfunction
    reg        lsb;
    reg        mem_we;
    reg [7:0]  mem_waddr;
    reg [ROW_BITS-1:0] mem_wdata;
    reg [NENG-1:0] tx_wr, rx_rd;
    reg [7:0]  tx_data;

    wire [NENG*NL-1:0] lane_val, lane_oe;
    wire [NENG*8-1:0]  rx_data, pc, err_count, valid_count, err_pc;
    wire [NENG-1:0]    rx_empty, tx_full, err_latched, halted;
    wire [NENG*2-1:0]  err_code;
    wire [NENG*16-1:0] err_tick;
    wire [NENG*3-1:0]  err_lane;
    wire [7:0]         edit_cnt, r_edit_cnt;

    // ---------------- wired bus ----------------
    reg [NL-1:0] ext_pull = 0;       // the testbench as an outside device (open drain)
    reg [NL-1:0] pull, hi_drv;
    integer k;
    always @* begin
        pull = ext_pull; hi_drv = 0;
        for (k = 0; k < NENG; k = k + 1) begin
            pull   = pull   | rotl(lane_oe[k*NL +: NL] & ~lane_val[k*NL +: NL], lshp[k*3 +: 3]);
            hi_drv = hi_drv | rotl(lane_oe[k*NL +: NL] &  lane_val[k*NL +: NL], lshp[k*3 +: 3]);
        end
    end
    wire [NL-1:0] bus = ~pull;
    wire [NENG*NL-1:0] lin;
    genvar gl;
    generate for (gl = 0; gl < NENG; gl = gl + 1) begin : lsh_in
        assign lin[gl*NL +: NL] = rotr(bus, lshp[gl*3 +: 3]);
    end endgenerate

    // ---------------- always-on checks ----------------
    integer contention = 0;
    always @(posedge clk) if (run && |(hi_drv & pull)) contention = contention + 1;
    integer kk;
    always @(posedge clk)
        for (kk = 0; kk < NENG; kk = kk + 1)
            if (run && role[kk] == 2'd2 && lane_oe[kk*NL +: NL] != 0) begin
                $display("FAIL: MON engine %0d drove lanes %b at %0t", kk, lane_oe[kk*NL +: NL], $time);
                $fatal(1);
            end

    // ---------------- N15: independent SPI sniffer ----------------
    // Decodes lanes cs=0 sck=1 mosi=2 miso=3 straight from the bus, by the SPI
    // mode definition only: CPOL = idle SCK level, CPHA = 0 samples on the
    // leading edge, 1 on the trailing edge. Knows nothing about the engine.
    reg [1:0] sn_mode = 0;
    reg [2:0] sn_sh = 0;             // N17: sniff bus lanes shifted by this much
    wire [NL-1:0] snb = rotr(bus, sn_sh);
    reg       sn_on = 0, sn_sck_q = 0;
    reg [7:0] sn_mosi, sn_miso;
    integer   sn_bits = 0, sn_n = 0, sn_bad = 0;
    reg [7:0] sn_q [0:63];           // mosi, miso, mosi, miso, ...
    reg       sn_cs_q = 1;
    always @(posedge clk) begin
        if (sn_on) begin
            if (sn_cs_q && !snb[0] && snb[1] != sn_mode[1]) sn_bad = sn_bad + 1;   // CS fell, SCK not at CPOL
            if (!sn_cs_q && snb[0] && sn_bits != 0) sn_bad = sn_bad + 1;           // CS rose mid-byte
            if (snb[0]) sn_bits = 0;
            else if (snb[1] != sn_sck_q && ((sn_sck_q == sn_mode[1]) ^ sn_mode[0])) begin
                sn_mosi = {sn_mosi[6:0], snb[2]}; sn_miso = {sn_miso[6:0], snb[3]};
                sn_bits = sn_bits + 1;
                if (sn_bits == 8) begin
                    sn_q[sn_n] = sn_mosi; sn_q[sn_n + 1] = sn_miso; sn_n = sn_n + 2; sn_bits = 0;
                end
            end
        end
        sn_sck_q <= snb[1]; sn_cs_q <= snb[0];
    end

    // ---------------- program memory: one IHP 256x48 SRAM per engine ----------------
    // The cluster under test fetches from the IHP behavioural model of the
    // RM_IHPSG13_1P_256x48 macro, wired as in src/project.v (one port: a row write
    // or the engine's fetch read each edge).
    wire [NENG*8-1:0]  prog_addr;
    wire [NENG*48-1:0] prog_data;
    genvar gs;
    generate for (gs = 0; gs < NENG; gs = gs + 1) begin : sram
        RM_IHPSG13_1P_256x48_c2_bm_bist m (
            .A_CLK(clk), .A_MEN(1'b1), .A_WEN(mem_we), .A_REN(~mem_we),
            .A_ADDR(mem_we ? mem_waddr : prog_addr[gs*8 +: 8]), .A_DIN(mem_wdata), .A_DLY(1'b1),
            .A_DOUT(prog_data[gs*48 +: 48]), .A_BM({48{1'b1}}),
            .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
            .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(48'd0), .A_BIST_BM(48'd0));
    end endgenerate

    protoemu_cluster #(.NENG(NENG), .DEPTH(256), .AW(8), .FIFO_AW(4), .EXT_MEM(1)) cl (
        .clk(clk), .rst_n(rst_n), .mem_we({`MEMWE_W{mem_we}}), .mem_waddr(mem_waddr), .mem_wdata(mem_wdata),
        .prog_addr(prog_addr), .prog_data(prog_data),
        .bridge(bridge), .edit_en(edit_en), .edit_m(edit_m), .edit_k(edit_k), .edit_r(edit_r),
        .edit_clr(1'b0), .run(run ? run_mask : {NENG{1'b0}}), .role({role[3], role[2], role[1], role[0]}), .p0({p0e[3], p0e[2], p0e[1], p0e[0]}),
        .p1({NENG{16'd1}}), .p2({NENG{16'd1}}), .wdt({NENG{wdt}}), .od({NENG{od}}), .inv({NENG{inv}}), .nrzi(nrzi_v),
        .lsb_first(per_eng ? lse : {NENG{lsb}}), .errvec({ev[3], ev[2], ev[1], ev[0]}),
        .entry(per_eng ? ent : {NENG{8'd0}}),
        .lane_in(lin), .lane_val(lane_val), .lane_oe(lane_oe),
        .tx_wr(tx_wr), .tx_data(tx_data), .tx_full(tx_full), .rx_rd(rx_rd), .rx_data(rx_data),
        .rx_empty(rx_empty), .pc(pc), .err_count(err_count), .valid_count(valid_count),
        .err_pc(err_pc), .err_latched(err_latched), .halted(halted), .err_code(err_code),
        .err_tick(err_tick), .err_lane(err_lane), .edit_count(edit_cnt));

    // ---------------- SRAM vs flop lockstep (plan B5/D1) ----------------
    // A twin cluster with the old flip-flop program memory (EXT_MEM = 0) gets the
    // same inputs every cycle. Every output is compared on every clock edge for
    // the whole run (all tests below), so any extra wait state, lost fetch or
    // wrong row from the SRAM shows up as a mismatch on the first cycle it
    // matters. Equal outputs every cycle = same per-cycle behaviour and the same
    // cycle count for every program.
    wire [NENG*NL-1:0] r_lane_val, r_lane_oe;
    wire [NENG*8-1:0]  r_rx_data, r_pc, r_err_count, r_valid_count, r_err_pc;
    wire [NENG-1:0]    r_rx_empty, r_tx_full, r_err_latched, r_halted;
    wire [NENG*2-1:0]  r_err_code;
    wire [NENG*16-1:0] r_err_tick;
    wire [NENG*3-1:0]  r_err_lane;
    protoemu_cluster #(.NENG(NENG), .DEPTH(256), .AW(8), .FIFO_AW(4), .EXT_MEM(0)) twin (
        .clk(clk), .rst_n(rst_n), .mem_we({`MEMWE_W{mem_we}}), .mem_waddr(mem_waddr), .mem_wdata(mem_wdata),
        .prog_addr(), .prog_data({NENG*48{1'b0}}),
        .bridge(bridge), .edit_en(edit_en), .edit_m(edit_m), .edit_k(edit_k), .edit_r(edit_r),
        .edit_clr(1'b0), .run(run ? run_mask : {NENG{1'b0}}), .role({role[3], role[2], role[1], role[0]}), .p0({p0e[3], p0e[2], p0e[1], p0e[0]}),
        .p1({NENG{16'd1}}), .p2({NENG{16'd1}}), .wdt({NENG{wdt}}), .od({NENG{od}}), .inv({NENG{inv}}), .nrzi(nrzi_v),
        .lsb_first(per_eng ? lse : {NENG{lsb}}), .errvec({ev[3], ev[2], ev[1], ev[0]}),
        .entry(per_eng ? ent : {NENG{8'd0}}),
        .lane_in(lin), .lane_val(r_lane_val), .lane_oe(r_lane_oe),
        .tx_wr(tx_wr), .tx_data(tx_data), .tx_full(r_tx_full), .rx_rd(rx_rd), .rx_data(r_rx_data),
        .rx_empty(r_rx_empty), .pc(r_pc), .err_count(r_err_count), .valid_count(r_valid_count),
        .err_pc(r_err_pc), .err_latched(r_err_latched), .halted(r_halted), .err_code(r_err_code),
        .err_tick(r_err_tick), .err_lane(r_err_lane), .edit_count(r_edit_cnt));
    wire [NENG*(2*NL + 5*8 + 4 + 2 + 16 + 3)+7:0] sig_dut = {lane_val, lane_oe, rx_data, pc,
        err_count, valid_count, err_pc, rx_empty, tx_full, err_latched, halted, err_code, err_tick, err_lane, edit_cnt};
    wire [NENG*(2*NL + 5*8 + 4 + 2 + 16 + 3)+7:0] sig_ref = {r_lane_val, r_lane_oe, r_rx_data, r_pc,
        r_err_count, r_valid_count, r_err_pc, r_rx_empty, r_tx_full, r_err_latched, r_halted, r_err_code,
        r_err_tick, r_err_lane, r_edit_cnt};
    integer lock_cycles = 0, run_cycles = 0;
    always @(posedge clk) begin
        if (rst_n && !mem_we) begin
            if (sig_dut !== sig_ref) begin
                $display("FAIL: SRAM build differs from the flop build at %0t: pc %h vs %h, lanes %b vs %b",
                         $time, pc, r_pc, lane_val, r_lane_val);
                $fatal(1);
            end
            lock_cycles = lock_cycles + 1;
            if (run) run_cycles = run_cycles + 1;
        end
    end

    // ---------------- helpers ----------------
    reg [ROW_BITS-1:0] img [0:255];
    integer i, j, n, seed = 20261213;

    function [7:0] errc(input integer e); errc = err_count[e*8 +: 8]; endfunction
    function [7:0] frames(input integer e); frames = valid_count[e*8 +: 8]; endfunction

    task fail(input [8*80-1:0] msg);
        begin $display("FAIL: %0s", msg); $fatal(1); end
    endtask

    task write_image(input integer rows);
        begin
            run = 0; rst_n = 0; tx_wr = 0; rx_rd = 0; tx_data = 0; ext_pull = 0; contention = 0;
            @(negedge clk);
            mem_we = 1;
            for (i = 0; i < rows; i = i + 1) begin
                mem_waddr = i; mem_wdata = img[i];
                @(negedge clk);
            end
            mem_we = 0;
            rst_n = 1;
            @(negedge clk);          // one cycle with run=0 loads entry
        end
    endtask

    task load(input [8*32-1:0] file, input integer rows, input [NL-1:0] od_i, input lsb_i,
              input [7:0] ea, input [7:0] eb, input [7:0] em, input [15:0] p);
        begin
            for (i = 0; i < 256; i = i + 1) img[i] = 0;
            $readmemh(file, img, 0, rows - 1);
            role[0] = 2'd0; role[1] = 2'd1; role[2] = 2'd2; role[3] = 2'd2;
            ev[0] = ea; ev[1] = eb; ev[2] = em; ev[3] = em; run_mask = 4'b0111; nrzi_v = 0;
            edit_en = 0; edit_m = 0; edit_k = 0; edit_r = 0;
            p0e[0] = p; p0e[1] = p; p0e[2] = p; p0e[3] = p; wdt = 16'd4000; od = od_i; lsb = lsb_i; inv = 0;
            bridge = 0; per_eng = 0; lshp = 0; sn_sh = 0;
            write_image(256);
        end
    endtask

    task push(input integer e, input [7:0] b);
        begin tx_wr = 0; tx_wr[e] = 1; tx_data = b; @(negedge clk); tx_wr = 0; end
    endtask

    reg [7:0] exp_q [0:63];          // expected bytes for expect_rx
    task expect_rx(input integer e, input [8*24-1:0] what, input integer cnt);
        reg [7:0] got;
        begin
            for (j = 0; j < cnt; j = j + 1) begin
                if (rx_empty[e]) begin
                    $display("FAIL %0s: engine %0d RX empty after %0d of %0d bytes", what, e, j, cnt); $fatal(1);
                end
                got = rx_data[e*8 +: 8];
                if (got !== exp_q[j]) begin
                    $display("FAIL %0s: engine %0d byte %0d = %02h, expected %02h", what, e, j, got, exp_q[j]);
                    $fatal(1);
                end
                rx_rd = 0; rx_rd[e] = 1; @(negedge clk); rx_rd = 0;
            end
            if (!rx_empty[e]) begin $display("FAIL %0s: engine %0d has extra RX bytes", what, e); $fatal(1); end
        end
    endtask

    task drain(input integer e);
        begin
            while (!rx_empty[e]) begin rx_rd = 0; rx_rd[e] = 1; @(negedge clk); rx_rd = 0; end
        end
    endtask

    task expect_clean(input [8*24-1:0] what, input [7:0] frames_b);
        integer e;
        begin
            for (e = 0; e < NENG; e = e + 1)
                if (errc(e) != 0) begin
                    $display("FAIL %0s: engine %0d err_count %0d (code %0d pc %0d lane %0d)", what, e,
                             errc(e), err_code[e*2 +: 2], err_pc[e*8 +: 8], err_lane[e*3 +: 3]);
                    $fatal(1);
                end
            if (frames(1) != frames_b) begin
                $display("FAIL %0s: listener counted %0d frames, expected %0d", what, frames(1), frames_b);
                $fatal(1);
            end
            if (contention != 0) begin $display("FAIL %0s: bus contention", what); $fatal(1); end
        end
    endtask

    task expect_err(input integer e, input [8*24-1:0] what, input [1:0] code, input [7:0] epc, input [2:0] lane);
        begin
            if (!err_latched[e] || err_code[e*2 +: 2] != code || err_pc[e*8 +: 8] != epc ||
                err_lane[e*3 +: 3] != lane) begin
                $display("FAIL %0s: engine %0d latched=%0d code %0d pc %0d lane %0d, expected code %0d pc %0d lane %0d",
                         what, e, err_latched[e], err_code[e*2 +: 2], err_pc[e*8 +: 8], err_lane[e*3 +: 3],
                         code, epc, lane);
                $fatal(1);
            end
        end
    endtask

    // independent reference UART talker on lane 0 (8N1, LSB first); bitlen in cycles
    task ref_uart(input [7:0] b, input integer bitlen, input stop_bit);
        integer t;
        begin
            ext_pull[0] = 1; repeat (bitlen) @(negedge clk);                  // start
            for (t = 0; t < 8; t = t + 1) begin
                ext_pull[0] = ~b[t]; repeat (bitlen) @(negedge clk);
            end
            ext_pull[0] = ~stop_bit; repeat (bitlen) @(negedge clk);          // stop
            ext_pull[0] = 0; repeat (bitlen) @(negedge clk);                   // idle gap
        end
    endtask

    // ---------------- lemma: every single-row combination ----------------
    function [ROW_BITS-1:0] lane_field(input [7:0] ops, input [3:0] own);
        integer q;
        begin
            lane_field = 0;
            for (q = 0; q < 4; q = q + 1)
                lane_field[3*q +: 3] = {own[q], ops[2*q +: 2]};
        end
    endfunction

    task lemma(input [15:0] P, input rb, output integer fails);
        integer c, o, q;
        reg [7:0] ops, pre_ops;
        reg has_dat;
        begin
            fails = 0;
            role[0] = 2'd0; role[1] = 2'd1; role[2] = 2'd2; role[3] = 2'd2;
            ev[0] = 0; ev[1] = 0; ev[2] = 0; ev[3] = 0; wdt = 0; lsb = 0;
            od = 0; od[1] = 1; od[3] = 1;
            p0e[0] = P; p0e[1] = P; p0e[2] = P; p0e[3] = P;
            for (c = 0; c < 256; c = c + 1) begin
                for (o = 0; o < 16; o = o + 1) begin
                    ops = c; pre_ops = 0; has_dat = 0;
                    for (q = 0; q < 4; q = q + 1) begin
                        if (ops[2*q +: 2] == 2'd1) pre_ops[2*q +: 2] = 2'd2;      // C0 <- start from 1
                        if (ops[2*q +: 2] == 2'd2) pre_ops[2*q +: 2] = 2'd1;      // C1 <- start from 0
                        if (ops[2*q +: 2] == 2'd3) has_dat = 1;
                    end
                    img[0] = lane_field(pre_ops, o) | (1 << F_OMODE);            // tsel P0, obs=full
                    img[1] = lane_field(ops, o) | (1 << F_OMODE) | (has_dat << F_SHIFT);
`ifdef LAB_C
                    img[1] = img[1] | (rb << F_RB);
`endif
                    img[2] = 8 << F_CTL;                                          // halt
                    write_image(3);
                    run = 1;
                    repeat (3 * (P + FL) + 12) @(negedge clk);
                    if (err_count != 0 || contention != 0 || (halted & run_mask) != run_mask) fails = fails + 1;
                end
            end
        end
    endtask

    // N15: independent reference SPI controller on lanes cs/sck/mosi (open drain
    // with pull-ups), any mode, MSB first, H cycles per SCK half period; miso
    // is sampled on the mode's sample edge.
    task ref_spi(input [1:0] md, input [7:0] mo, input integer H, output [7:0] mi);
        integer t;
        begin
            ext_pull[1] = ~md[1]; ext_pull[2] = 0;             // SCK idles at CPOL
            repeat (H) @(negedge clk);
            ext_pull[0] = 1;                                   // CS low
            if (!md[0]) ext_pull[2] = ~mo[7];
            repeat (H) @(negedge clk);
            for (t = 7; t >= 0; t = t - 1) begin
                ext_pull[1] = md[1];                           // leading edge
                if (md[0]) ext_pull[2] = ~mo[t]; else mi[t] = bus[3];
                repeat (H) @(negedge clk);
                ext_pull[1] = ~md[1];                          // trailing edge
                if (md[0]) mi[t] = bus[3]; else if (t > 0) ext_pull[2] = ~mo[t - 1];
                repeat (H) @(negedge clk);
            end
            ext_pull[0] = 0; ext_pull[2] = 0;                  // CS high
            repeat (4 * H) @(negedge clk);
        end
    endtask

    task sniff_start(input [1:0] md);
        begin sn_mode = md; sn_n = 0; sn_bad = 0; sn_bits = 0; sn_on = 1; end
    endtask

    // N17: the SPI MON's RX queue is read while the test runs (2 bytes per frame)
    reg [7:0] mq [0:63];
    integer mq_n;
    task mon_drain;
        begin
            while (!rx_empty[2]) begin
                mq[mq_n] = rx_data[23:16]; mq_n = mq_n + 1;
                rx_rd = 3'b100; @(negedge clk); rx_rd = 0;
            end
            drain(1);                // the SPI controller's MISO bytes (FF: nobody drives MISO)
        end
    endtask

    // ---------------- N16: USB-shaped NRZI on a differential pair ----------------
    // Watches lanes dp=0, dm=1 while usb_on: counts SE1 (both pins high, never
    // legal) and SE0 cycles (both low: end of packet).
    reg usb_on = 0;
    integer usb_se1 = 0, usb_se0 = 0;
    always @(posedge clk) if (usb_on) begin
        if (bus[0] && bus[1] && lane_oe[1:0] == 2'b11) usb_se1 = usb_se1 + 1;   // while engine 0 drives
        if (!bus[0] && !bus[1]) usb_se0 = usb_se0 + 1;
    end
    // Independent reference talker: its own NRZI encoder (USB rule: 0 = change
    // level, 1 = hold), K start, bytes LSB first with no gaps, SE0 SE0 J end.
    // Drives the pins through ext_pull only (dp, and dm = not dp); bitlen in cycles.
    reg ru_lvl;
    task ru_set(input l); begin ru_lvl = l; ext_pull[0] = ~l; ext_pull[1] = l; end endtask
    task ref_usb(input [23:0] bytes, input integer bitlen, input bad_eop);
        integer t;
        begin
            ru_set(1); repeat (3 * bitlen) @(negedge clk);                  // idle J
            ru_set(0); repeat (bitlen) @(negedge clk);                      // K
            for (t = 0; t < 24; t = t + 1) begin
                if (!bytes[t]) ru_set(~ru_lvl);
                repeat (bitlen) @(negedge clk);
            end
            if (bad_eop) ru_set(1); else begin ext_pull[0] = 1; ext_pull[1] = 1; end   // SE0 (or J)
            repeat (2 * bitlen) @(negedge clk);
            ru_set(1); repeat (4 * bitlen) @(negedge clk);                  // J, idle
        end
    endtask

    // ---------------- idea 2: edge-timing probe on bus lane 0 ----------------
    reg         probe_clr = 0;
    wire [7:0]  probe_edges;
    wire [15:0] probe_gap;
    protoemu_probe probe (.clk(clk), .rst_n(rst_n), .clear(probe_clr), .line(bus[0]),
        .edges(probe_edges), .min_gap(probe_gap));

    // ---------------- independent I2C target (ACKs every byte) ----------------
    // scl = bus lane 0, sda = bus lane 1. After a START it counts SCL rises; it
    // pulls SDA low from the SCL fall after the 8th rise to the SCL fall after the
    // 9th (the ACK bit), for every byte, until a STOP.
    reg i2c_tgt = 0, it_act = 0, it_scl_q = 1, it_sda_q = 1;
    integer it_bits = 0;
    always @(posedge clk) begin
        if (i2c_tgt) begin
            if (it_scl_q && bus[0] && it_sda_q && !bus[1] && !ext_pull[1]) begin it_act = 1; it_bits = 0; end
            else if (it_scl_q && bus[0] && !it_sda_q && bus[1]) begin it_act = 0; ext_pull[1] = 0; end
            else if (it_act) begin
                if (!it_scl_q && bus[0]) it_bits = it_bits + 1;
                if (it_scl_q && !bus[0]) begin
                    if (it_bits == 8) ext_pull[1] = 1;
                    else if (it_bits == 9) begin ext_pull[1] = 0; it_bits = 0; end
                end
            end
        end
        it_scl_q = bus[0]; it_sda_q = bus[1];
    end

    integer gsel, gbest, L, nedit, e;
    reg [7:0] ckeep [0:3];
    integer fails_a, fails_b, nb, P, bl, m, sn_wrong;
    reg [23:0] ub;
    reg [7:0] rb_got;
    reg [7:0] b;

    initial begin
        if ($test$plusargs("dump")) begin $dumpfile("tb_selfcheck.fst"); $dumpvars(0, tb_selfcheck); end

        // ---- UART 8N1, fixed data ----
        load("programs/uart.mem", UART_ROWS, UART_OD, UART_LSB, UART_EV_A, UART_EV_B, UART_EV_M, 16'd9);
        run = 1;
        push(0, 8'h55); push(0, 8'hA3); push(0, 8'h00);
        repeat (1500) @(negedge clk);
        expect_clean("uart", 8'd3);
        exp_q[0] = 8'h55; exp_q[1] = 8'hA3; exp_q[2] = 8'h00;
        expect_rx(1, "uart B", 3); expect_rx(2, "uart MON", 3);
        $display("ok  uart: B and MON received 55 a3 00, no errors");

        // ---- UART, random data and periods ----
        for (n = 0; n < 4; n = n + 1) begin
            P = 7 + ({$random(seed)} % 24);
            load("programs/uart.mem", UART_ROWS, UART_OD, UART_LSB, UART_EV_A, UART_EV_B, UART_EV_M, P);
            run = 1;
            for (j = 0; j < 5; j = j + 1) begin exp_q[j] = $random(seed); push(0, exp_q[j]); end
            repeat (5 * 12 * (P + FL) + 200) @(negedge clk);
            expect_clean("uart random", 8'd5);
            expect_rx(1, "uart random B", 5); expect_rx(2, "uart random MON", 5);
        end
        $display("ok  uart: 4 random periods x 5 random bytes");

        // ---- UART from an independent reference talker, +-2.5% bit length ----
        for (n = 0; n < 2; n = n + 1) begin
            load("programs/uart.mem", UART_ROWS, UART_OD, UART_LSB, UART_EV_A, UART_EV_B, UART_EV_M, 40 - FL);   // bit = P0 + FL = 40
            role[0] = 2'd2;                                  // no engine talks: the testbench does
            run = 1;
            repeat (60) @(negedge clk);                      // line idle before the first frame
            bl = (n == 0) ? 41 : 39;                         // nominal 40 = P0 + FL
            for (j = 0; j < 4; j = j + 1) begin exp_q[j] = $random(seed); ref_uart(exp_q[j], bl, 1); end
            repeat (100) @(negedge clk);
            expect_clean("uart ref", 8'd4);
            expect_rx(1, "uart ref B", 4);
        end
        $display("ok  uart: reference talker at +2.5%% and -2.5%% received");

        // ---- broken: bad stop bit, flagged at the stop row, then recovers ----
        load("programs/uart.mem", UART_ROWS, UART_OD, UART_LSB, UART_EV_A, UART_EV_B, UART_EV_M, 40 - FL);   // bit = P0 + FL = 40
        role[0] = 2'd2;
        run = 1;
        repeat (60) @(negedge clk);
        ref_uart(8'h41, 40, 0);                              // stop bit low
        repeat (120) @(negedge clk);
        ref_uart(8'h42, 40, 1); ref_uart(8'h43, 40, 1);
        repeat (100) @(negedge clk);
        expect_err(1, "bad stop B", 2'd1, 8'd3, 3'd0);
        expect_err(2, "bad stop MON", 2'd1, 8'd3, 3'd0);
        if (errc(1) != 1 || frames(1) != 2) fail("bad stop: expected exactly 1 error and 2 good frames");
        exp_q[0] = 8'h42; exp_q[1] = 8'h43;
        expect_rx(1, "bad stop B", 2); expect_rx(2, "bad stop MON", 2);
        $display("ok  uart: bad stop bit flagged at the stop row (pc 3, lane 0), then 42 43 received");

        // ---- broken: start glitch rejected at the start row ----
        load("programs/uart.mem", UART_ROWS, UART_OD, UART_LSB, UART_EV_A, UART_EV_B, UART_EV_M, 40 - FL);   // bit = P0 + FL = 40
        role[0] = 2'd2;
        run = 1;
        repeat (30) @(negedge clk);
        ext_pull[0] = 1; repeat (10) @(negedge clk); ext_pull[0] = 0;
        repeat (120) @(negedge clk);
        ref_uart(8'h99, 40, 1);
        repeat (100) @(negedge clk);
        expect_err(1, "glitch", 2'd1, 8'd1, 3'd0);
        exp_q[0] = 8'h99; expect_rx(1, "glitch B", 1);
        $display("ok  uart: start glitch flagged at the start row, then 99 received");

        // ---- SPI mode 0 full duplex, fixed and random ----
        load("programs/spi_mode0.mem", SPI_MODE0_ROWS, SPI_MODE0_OD, SPI_MODE0_LSB, SPI_MODE0_EV_A,
             SPI_MODE0_EV_B, SPI_MODE0_EV_M, 16'd9);
        push(1, 8'h11); push(1, 8'hEE); push(0, 8'h5A); push(0, 8'hC3);
        run = 1;
        repeat (1500) @(negedge clk);
        expect_clean("spi", 8'd2);
        exp_q[0] = 8'h5A; exp_q[1] = 8'hC3; expect_rx(1, "spi B", 2);
        exp_q[0] = 8'h11; exp_q[1] = 8'hEE; expect_rx(0, "spi A", 2);
        exp_q[0] = 8'h5A; exp_q[1] = 8'h11; exp_q[2] = 8'hC3; exp_q[3] = 8'hEE; expect_rx(2, "spi MON", 4);
        for (n = 0; n < 3; n = n + 1) begin
            P = 9 + ({$random(seed)} % 12);
            load("programs/spi_mode0.mem", SPI_MODE0_ROWS, SPI_MODE0_OD, SPI_MODE0_LSB, SPI_MODE0_EV_A,
                 SPI_MODE0_EV_B, SPI_MODE0_EV_M, P);
            for (j = 0; j < 3; j = j + 1) begin
                exp_q[j] = $random(seed); exp_q[8 + j] = $random(seed);
                push(0, exp_q[j]); push(1, exp_q[8 + j]);
            end
            run = 1;
            repeat (3 * 22 * (P + FL) + 300) @(negedge clk);
            expect_clean("spi random", 8'd3);
            expect_rx(1, "spi random B", 3);
            for (j = 0; j < 3; j = j + 1) exp_q[j] = exp_q[8 + j];
            expect_rx(0, "spi random A", 3);
        end
        $display("ok  spi: full duplex, fixed and 3 random periods x 3 random byte pairs, MON saw both");

        // ---- broken: SPI clock stops mid-byte -> watchdog; CS released mid-byte -> mismatch ----
        load("programs/spi_mode0.mem", SPI_MODE0_ROWS, SPI_MODE0_OD, SPI_MODE0_LSB, SPI_MODE0_EV_A,
             SPI_MODE0_EV_B, SPI_MODE0_EV_M, 16'd9);
        role[0] = 2'd2; wdt = 16'd200;                       // the testbench is the controller
        push(1, 8'h77);
        run = 1;
        ext_pull[1] = 1; repeat (40) @(negedge clk);         // SCK idles low
        ext_pull[0] = 1; repeat (400) @(negedge clk);        // CS low, then no clock at all
        expect_err(1, "sck stall", 2'd2, 8'd4, 3'd1);
        load("programs/spi_mode0.mem", SPI_MODE0_ROWS, SPI_MODE0_OD, SPI_MODE0_LSB, SPI_MODE0_EV_A,
             SPI_MODE0_EV_B, SPI_MODE0_EV_M, 16'd9);
        role[0] = 2'd2;
        push(1, 8'h77);
        run = 1;
        ext_pull[1] = 1; repeat (40) @(negedge clk);
        ext_pull[0] = 1; repeat (30) @(negedge clk);
        for (j = 0; j < 3; j = j + 1) begin                  // three SCK pulses
            ext_pull[1] = 0; repeat (15) @(negedge clk); ext_pull[1] = 1; repeat (15) @(negedge clk);
        end
        ext_pull[0] = 0;                                     // CS released mid-byte, clock keeps going
        for (j = 0; j < 2; j = j + 1) begin
            ext_pull[1] = 0; repeat (15) @(negedge clk); ext_pull[1] = 1; repeat (15) @(negedge clk);
        end
        repeat (50) @(negedge clk);
        if (!err_latched[1] || err_code[3:2] != 2'd1 || err_lane[5:3] != 3'd0)
            fail("spi cs released mid-byte not flagged on lane 0");
        if (!rx_empty[1]) fail("spi cs released mid-byte: a byte was stored anyway");
        $display("ok  spi: stopped clock timed out at the rise row; CS released mid-byte flagged");

        // ---- N15: SPI modes 0-3 from two programs + the SCK polarity bit ----
        // Engine A talks to engine B, MON watches; the independent sniffer decodes
        // the pins in the mode under test and must see exactly the bytes sent.
        for (m = 0; m < 4; m = m + 1) begin
            P = 9 + ({$random(seed)} % 10);
            if (m % 2) load("programs/spi_mode1.mem", SPI_MODE1_ROWS, SPI_MODE1_OD, SPI_MODE1_LSB,
                            SPI_MODE1_EV_A, SPI_MODE1_EV_B, SPI_MODE1_EV_M, P);
            else       load("programs/spi_mode0.mem", SPI_MODE0_ROWS, SPI_MODE0_OD, SPI_MODE0_LSB,
                            SPI_MODE0_EV_A, SPI_MODE0_EV_B, SPI_MODE0_EV_M, P);
            inv = (m >= 2) ? 4'b0010 : 4'b0000;               // CPOL = polarity of the SCK lane
            for (j = 0; j < 3; j = j + 1) begin
                exp_q[j] = $random(seed); exp_q[8 + j] = $random(seed);
                push(0, exp_q[j]); push(1, exp_q[8 + j]);
            end
            for (j = 0; j < 3; j = j + 1) begin exp_q[16 + 2*j] = exp_q[j]; exp_q[17 + 2*j] = exp_q[8 + j]; end
            sniff_start(m);
            run = 1;
            repeat (3 * 22 * (P + FL) + 300) @(negedge clk);
            sn_on = 0;
            if (bus[1] !== m[1]) begin $display("FAIL spi mode %0d: SCK idles at %b", m, bus[1]); $fatal(1); end
            expect_clean("spi modes", 8'd3);
            if (sn_bad != 0 || sn_n != 6) begin
                $display("FAIL spi mode %0d: sniffer bad=%0d bytes=%0d", m, sn_bad, sn_n); $fatal(1);
            end
            for (j = 0; j < 6; j = j + 1)
                if (sn_q[j] !== exp_q[16 + j]) begin
                    $display("FAIL spi mode %0d: sniffer byte %0d = %02h, expected %02h", m, j, sn_q[j], exp_q[16 + j]);
                    $fatal(1);
                end
            for (j = 0; j < 6; j = j + 1) exp_q[32 + j] = exp_q[16 + j];
            expect_rx(1, "spi modes B", 3);
            for (j = 0; j < 3; j = j + 1) exp_q[j] = exp_q[8 + j];
            expect_rx(0, "spi modes A", 3);
            for (j = 0; j < 6; j = j + 1) exp_q[j] = exp_q[32 + j];
            expect_rx(2, "spi modes MON", 6);
        end
        // control: the sniffer is not fooled; mode-1 traffic decoded as mode 0 disagrees
        load("programs/spi_mode1.mem", SPI_MODE1_ROWS, SPI_MODE1_OD, SPI_MODE1_LSB,
             SPI_MODE1_EV_A, SPI_MODE1_EV_B, SPI_MODE1_EV_M, 16'd11);
        push(0, 8'h96); push(1, 8'h3C);
        sniff_start(2'd0);
        run = 1;
        repeat (22 * (11 + FL) + 300) @(negedge clk);
        sn_on = 0;
        sn_wrong = (sn_bad != 0) || (sn_n != 2) || (sn_q[0] !== 8'h96) || (sn_q[1] !== 8'h3C);
        if (!sn_wrong) fail("spi control: mode-1 traffic decoded cleanly as mode 0");
        $display("ok  spi N15: modes 0-3 from 2 programs + SCK polarity, A/B/MON and the pin sniffer agree");

        // ---- N15: independent reference controller in every mode -> engine B (peripheral), MON x2 ----
        for (m = 0; m < 4; m = m + 1) begin
            P = 9 + ({$random(seed)} % 10);
            if (m % 2) load("programs/spi_mode1.mem", SPI_MODE1_ROWS, SPI_MODE1_OD, SPI_MODE1_LSB,
                            SPI_MODE1_EV_A, SPI_MODE1_EV_B, SPI_MODE1_EV_M, P);
            else       load("programs/spi_mode0.mem", SPI_MODE0_ROWS, SPI_MODE0_OD, SPI_MODE0_LSB,
                            SPI_MODE0_EV_A, SPI_MODE0_EV_B, SPI_MODE0_EV_M, P);
            inv = (m >= 2) ? 4'b0010 : 4'b0000;
            role[0] = 2'd2;                                    // the testbench is the controller
            for (j = 0; j < 2; j = j + 1) begin
                exp_q[j] = $random(seed); exp_q[8 + j] = $random(seed); push(1, exp_q[8 + j]);
            end
            run = 1;
            repeat (20) @(negedge clk);
            for (j = 0; j < 2; j = j + 1) begin
                ref_spi(m, exp_q[j], P + FL + 2, rb_got);
                if (rb_got !== exp_q[8 + j]) begin
                    $display("FAIL spi ref mode %0d: controller read %02h, B sent %02h", m, rb_got, exp_q[8 + j]);
                    $fatal(1);
                end
            end
            expect_clean("spi ref", 8'd2);
            for (j = 0; j < 2; j = j + 1) begin exp_q[16 + 2*j] = exp_q[j]; exp_q[17 + 2*j] = exp_q[8 + j]; end
            expect_rx(1, "spi ref B", 2);
            for (j = 0; j < 4; j = j + 1) exp_q[j] = exp_q[16 + j];
            expect_rx(0, "spi ref MON0", 4);
            expect_rx(2, "spi ref MON2", 4);
        end
        $display("ok  spi N15: reference controller in modes 0-3 <-> engine B, both MONs decoded both directions");

        // ---- I2C write with ACK, fixed and random ----
        load("programs/i2c_write.mem", I2C_WRITE_ROWS, I2C_WRITE_OD, I2C_WRITE_LSB, I2C_WRITE_EV_A,
             I2C_WRITE_EV_B, I2C_WRITE_EV_M, 16'd9);
        push(0, 8'hA0); push(0, 8'h3C);
        run = 1;
        repeat (2000) @(negedge clk);
        expect_clean("i2c", 8'd1);
        exp_q[0] = 8'hA0; exp_q[1] = 8'h3C; expect_rx(1, "i2c B", 2); expect_rx(2, "i2c MON", 2);
        for (n = 0; n < 3; n = n + 1) begin
            P = 9 + ({$random(seed)} % 12);
            load("programs/i2c_write.mem", I2C_WRITE_ROWS, I2C_WRITE_OD, I2C_WRITE_LSB, I2C_WRITE_EV_A,
                 I2C_WRITE_EV_B, I2C_WRITE_EV_M, P);
            exp_q[0] = $random(seed); exp_q[1] = $random(seed);
            push(0, exp_q[0]); push(0, exp_q[1]);
            run = 1;
            repeat (45 * (P + FL) + 400) @(negedge clk);
            expect_clean("i2c random", 8'd1);
            expect_rx(1, "i2c random B", 2); expect_rx(2, "i2c random MON", 2);
        end
        $display("ok  i2c: write with ACK, fixed and 3 random periods/bytes, MON checked framing");

        // ---- broken: no target, every byte NACKed ----
        load("programs/i2c_write.mem", I2C_WRITE_ROWS, I2C_WRITE_OD, I2C_WRITE_LSB, I2C_WRITE_EV_A,
             I2C_WRITE_EV_B, I2C_WRITE_EV_M, 16'd9);
        role[1] = 2'd2;
        push(0, 8'hA0); push(0, 8'h12);
        run = 1;
        repeat (2000) @(negedge clk);
        if (errc(0) != 2) begin
            $display("FAIL i2c-nack: controller err_count %0d, expected 2 (one per NACKed byte)", errc(0)); $fatal(1);
        end
        $display("ok  i2c: no target -> exactly one error per NACKed byte");

        // ---- detector: one image, three MON engines at three baud guesses ----
        load("programs/uart.mem", UART_ROWS, UART_OD, UART_LSB, UART_EV_A, UART_EV_B, UART_EV_M, 16'd9);
        role[0] = 2'd2; role[1] = 2'd2; role[2] = 2'd2;
        p0e[0] = 12 - FL; p0e[1] = 24 - FL; p0e[2] = 48 - FL;
        wdt = 16'd3000;
        run = 1;
        repeat (60) @(negedge clk);
        ref_uart(8'h55, 24, 1); ref_uart(8'h0F, 24, 1); ref_uart(8'hC3, 24, 1);
        ref_uart(8'h81, 24, 1); ref_uart(8'h3C, 24, 1);
        repeat (200) @(negedge clk);
        if (errc(1) != 0 || frames(1) != 5) fail("detector: the right guess did not score 5 clean frames");
        if ((errc(0) == 0 && frames(0) == 5) || (errc(2) == 0 && frames(2) == 5))
            fail("detector: a wrong guess also scored clean");
        $display("ok  detector: only the engine at the right baud scored 5 clean frames (others %0d/%0d errs)",
                 errc(0), errc(2));

        // ---- N14 (idea 1, ported to lab-c Dec 17): long stream, listener clock off by +-4% ----
        for (n = 0; n < 2; n = n + 1) begin
            load("programs/stream.mem", STREAM_ROWS, STREAM_OD, STREAM_LSB, STREAM_EV_A, STREAM_EV_B,
                 STREAM_EV_M, 16'd100);
            p0e[1] = (n == 0) ? 16'd104 : 16'd96; role[2] = 2'd1;
            p0e[2] = p0e[1];
            run = 1;
            for (j = 0; j < 8; j = j + 1) begin exp_q[j] = $random(seed); push(0, exp_q[j]); end
            repeat (8 * 9 * (100 + FL) + 400) @(negedge clk);
            if (errc(1) != 0) fail("n14: tracking listener raised an error");
            for (j = 0; j < 7; j = j + 1) begin
                if (rx_empty[1] || rx_data[15:8] !== exp_q[j]) begin
                    $display("FAIL n14: tracking listener byte %0d wrong at %0s4%%", j, n ? "-" : "+"); $fatal(1);
                end
                rx_rd = 3'b110; @(negedge clk); rx_rd = 0;
            end
            // same stream, same mismatch, fixed-timing listener: must lose the data
            load("programs/stream_full.mem", STREAM_FULL_ROWS, STREAM_FULL_OD, STREAM_FULL_LSB,
                 STREAM_FULL_EV_A, STREAM_FULL_EV_B, STREAM_FULL_EV_M, 16'd100);
            p0e[1] = (n == 0) ? 16'd104 : 16'd96;
            run = 1;
            for (j = 0; j < 8; j = j + 1) push(0, exp_q[j]);
            repeat (8 * 9 * (100 + FL) + 400) @(negedge clk);
            nb = 0;
            for (j = 0; j < 7; j = j + 1) begin
                if (rx_empty[1] || rx_data[15:8] !== exp_q[j]) nb = nb + 1;
                rx_rd = 3'b010; @(negedge clk); rx_rd = 0;
            end
            if (nb == 0) fail("n14: the fixed-timing listener also decoded the stream (no benefit shown)");
        end
        $display("ok  n14: obs=track decodes a 64-bit stream at +4%% and -4%% clock mismatch; fixed timing fails");

        // ---- N16 (idea 1, ported to lab-c Dec 17): NRZI data lanes, USB-shaped packets on a differential pair ----
        // (a) engine A talks, B listens with its clock 4% off (both signs), MON at nominal
        for (n = 0; n < 2; n = n + 1) begin
            load("programs/usb_nrzi.mem", USB_NRZI_ROWS, USB_NRZI_OD, USB_NRZI_LSB, USB_NRZI_EV_A,
                 USB_NRZI_EV_B, USB_NRZI_EV_M, 16'd100);
            nrzi_v = {6'b0, 6'b000011, 6'b000011, 6'b000011}; inv = 6'b000010;                 // dp, dm NRZI; dm inverted (N15)
            p0e[1] = (n == 0) ? 16'd104 : 16'd96;
            usb_se1 = 0; usb_se0 = 0; usb_on = 1;
            run = 1;
            for (j = 0; j < 6; j = j + 1) begin exp_q[j] = $random(seed); push(0, exp_q[j]); end
            repeat (2 * (3 * (8 * (100 + FL + 4) + 3 * (FL + 1)) + 5 * (100 + FL)) + 600) @(negedge clk);
            usb_on = 0;
            expect_clean("n16 round trip", 6);
            expect_rx(1, "n16 B", 6);
            expect_rx(2, "n16 MON", 6);
            if (usb_se1 != 0) fail("n16: SE1 on the pair (dm is not the inverse of dp)");
            if (usb_se0 < 2 * 180) fail("n16: end-of-packet SE0 missing");
        end
        $display("ok  n16: NRZI pair A->B at +4%% and -4%% clock and MON: 2 packets x 3 bytes, no SE1, EOP seen");
        // (b) independent reference talker (own NRZI encoder, no gaps, +-3% bit length);
        //     B and engine 0 decode with NRZI on; MON has NRZI off as a control and must not
        for (n = 0; n < 2; n = n + 1) begin
            load("programs/usb_nrzi.mem", USB_NRZI_ROWS, USB_NRZI_OD, USB_NRZI_LSB, USB_NRZI_EV_A,
                 USB_NRZI_EV_B, USB_NRZI_EV_M, 16'd100);
            nrzi_v = {6'b0, 6'b0, 6'b000011, 6'b000011}; inv = 6'b000010;   // MON: NRZI off (control)
            role[0] = 2'd2; ev[0] = USB_NRZI_EV_M;       // engine 0 is a second listener here
            // a bit row lasts P + FL cycles (fetch), so P = nominal bit time - FL
            p0e[0] = 100 - FL; p0e[1] = 100 - FL; p0e[2] = 100 - FL;
            run = 1;
            for (m = 0; m < 4; m = m + 1) begin
                ub = {$random(seed)} & 24'hFFFFFF;
                if (m == 0) ub = 24'h000000;                // all transitions
                if (m == 1) ub = 24'h7E7E7E;                // six-bit runs of holds
                exp_q[m*3] = ub[7:0]; exp_q[m*3 + 1] = ub[15:8]; exp_q[m*3 + 2] = ub[23:16];
                ref_usb(ub, (n == 0) ? 97 : 103, 0);
            end
            if (errc(0) != 0 || errc(1) != 0) begin
                $display("FAIL n16 ref at %0d cycles/bit: errs %0d/%0d, B code %0d pc %0d lane %0d, eng0 code %0d pc %0d lane %0d", (n == 0) ? 97 : 103,
                         errc(0), errc(1), err_code[3:2], err_pc[15:8], err_lane[5:3], err_code[1:0], err_pc[7:0], err_lane[2:0]);
                $fatal(1);
            end
            expect_rx(1, "n16 ref B", 12);
            expect_rx(0, "n16 ref eng0", 12);
            nb = 0;
            for (j = 0; j < 12; j = j + 1) begin
                if (!rx_empty[2] && rx_data[23:16] !== exp_q[j]) nb = nb + 1;
                if (!rx_empty[2]) begin rx_rd = 3'b100; @(negedge clk); rx_rd = 0; end
            end
            if (nb == 0) fail("n16 ref: the NRZ (non-NRZI) control decoded the NRZI bytes");
        end
        $display("ok  n16: independent NRZI talker at 97 and 103 cycles/bit decoded by B and a 2nd listener; NRZ control fails");
        // (c) broken end of packet (J where SE0 belongs): flagged at eop1, lane dp
        load("programs/usb_nrzi.mem", USB_NRZI_ROWS, USB_NRZI_OD, USB_NRZI_LSB, USB_NRZI_EV_A,
             USB_NRZI_EV_B, USB_NRZI_EV_M, 16'd100);
        nrzi_v = {6'b0, 6'b000011, 6'b000011, 6'b000011}; inv = 6'b000010; role[0] = 2'd2; ev[0] = USB_NRZI_EV_M;
        p0e[0] = 100 - FL; p0e[1] = 100 - FL; p0e[2] = 100 - FL;
        run = 1;
        ref_usb(24'hA5C30F, 100, 1);
        expect_err(1, "n16 bad EOP", 2'd1, 8'd5, 3'd0);
        $display("ok  n16: a J in place of SE0 is flagged at the eop1 row on lane dp");

`ifdef LAB_C
        // ---- readback (lab-c): two role-A controllers on one open-drain line ----
        load("programs/arb.mem", ARB_ROWS, ARB_OD, ARB_LSB, ARB_EV_A, ARB_EV_B, ARB_EV_M, 16'd8);
        role[0] = 2'd0; role[1] = 2'd1; role[2] = 2'd0;
        push(0, 8'h5A); push(2, 8'h59);
        run = 1;
        repeat (400) @(negedge clk);
        if (!halted[0] || !halted[2] || frames(0) != 0 || frames(2) != 1) begin
            $display("FAIL arb: halted %b, frames %0d/%0d (expected loser 0, winner 1)", halted, frames(0), frames(2));
            $fatal(1);
        end
        exp_q[0] = 8'h59; expect_rx(1, "arb B", 1);
        if (|err_count) fail("arb: unexpected errors");
        $display("ok  arb: the 0x5a controller read back a 0, let go and halted; B got 59");

        // ---- readback: clock stretching (SCL is lane 0) ----
        load("programs/i2c_stretch.mem", I2C_STRETCH_ROWS, I2C_STRETCH_OD, I2C_STRETCH_LSB,
             I2C_STRETCH_EV_A, I2C_STRETCH_EV_B, I2C_STRETCH_EV_M, 16'd8);
        run = 1;
        repeat (100) @(negedge clk);
        ext_pull = 1;
        repeat (40) @(negedge clk);
        nb = frames(0);
        repeat (400) @(negedge clk);
        if (frames(0) != nb) fail("stretch: a clock completed while SCL was held low");
        ext_pull = 0;
        repeat (400) @(negedge clk);
        if (frames(0) < nb + 10) fail("stretch: clock did not resume");
        $display("ok  stretch: no clock while SCL held low, %0d clocks after release", frames(0) - nb);
`endif

`ifdef LAB_C
        // ---- N17 (lab-c): bridge, a protocol translator with no host in the loop ----
        // One image: UART at row 0, SPI mode 0 at row 8. Engine 0 = UART receiver on bus
        // lane 0; bridge bit 0 moves each received byte into engine 1's TX FIFO; engine 1 =
        // SPI controller on bus lanes 1-4; engine 2 = SPI MON on the same lanes. The
        // independent pin sniffer decodes the SPI side too. (a) matched speeds, (b) SPI ~6x
        // slower than the UART, 24 bytes back to back (both FIFOs fill): nothing may be lost.
        for (n = 0; n < 2; n = n + 1) begin
            load("programs/bridge.mem", BRIDGE_ROWS, 0, 0, 0, 0, 0, 16'd30);
            per_eng = 1; lse = 3'b001; ent = {BRIDGE_SPI_BASE[7:0], BRIDGE_SPI_BASE[7:0], 8'd0};
            lshp = {3'd1, 3'd1, 3'd0}; sn_sh = 1;
            role[0] = 2'd1; role[1] = 2'd0; role[2] = 2'd2;
            ev[0] = UART_EV_B; ev[1] = BRIDGE_SPI_EV; ev[2] = SPI_MODE0_EV_M + BRIDGE_SPI_BASE;
            p0e[0] = 30; p0e[1] = (n == 0) ? 16'd6 : 16'd120; p0e[2] = p0e[1];
            write_image(256);
            bridge = 3'b001;
            sniff_start(2'd0);
            run = 1;
            repeat (60) @(negedge clk);                      // line idle before the first frame
            m = (n == 0) ? 6 : 24;              // 24 at 3x slower fills both FIFOs: back-pressure
            mq_n = 0;
            for (j = 0; j < m; j = j + 1) begin
                exp_q[j] = $random(seed); if (j == 1) exp_q[j] = 8'h00;
                ref_uart(exp_q[j], 30 + FL, 1);
                mon_drain;
            end
            for (j = 0; j < m * (8 * 2 * (p0e[1] + FL) + 6 * (FL + 1) + 2 * (p0e[1] + FL)) + 400; j = j + 200) begin
                repeat (200) @(negedge clk); mon_drain;
            end
            for (j = 0; j < NENG; j = j + 1)
                if (errc(j) != 0) begin
                    $display("FAIL n17 bridge %0s: engine %0d err %0d code %0d pc %0d", n ? "slow" : "matched", j, errc(j),
                             err_code[j*2 +: 2], err_pc[j*8 +: 8]);
                    $fatal(1);
                end
            if (frames(0) != m) fail("n17: UART receiver frame count");
            if (!rx_empty[0]) fail("n17: bytes left in the UART receiver (bridge did not drain it)");
            if (sn_n != 2 * m || sn_bad != 0) begin
                $display("FAIL n17: sniffer saw %0d bytes (bad %0d), expected %0d", sn_n, sn_bad, 2 * m); $fatal(1);
            end
            for (j = 0; j < m; j = j + 1)
                if (sn_q[2*j] !== exp_q[j]) begin
                    $display("FAIL n17: SPI byte %0d on the pins = %02h, UART sent %02h", j, sn_q[2*j], exp_q[j]); $fatal(1);
                end
            // MON sees mosi, miso pairs; nobody drives MISO, so miso reads FF
            if (mq_n != 2 * m) fail("n17: SPI MON byte count");
            for (j = 0; j < m; j = j + 1)
                if (mq[2*j] !== exp_q[j] || mq[2*j + 1] !== 8'hFF) fail("n17: SPI MON byte mismatch");
            sn_on = 0; drain(1);
        end
        $display("ok  n17: UART in -> SPI out through the bridge, matched and 6x slower output (FIFOs fill, nothing lost), 6 and 24 bytes, pins decoded");
        // (c) UART -> UART at another speed, checked by a third engine: listen(talk(listen(x)))
        load("programs/uart.mem", UART_ROWS, UART_OD, UART_LSB, UART_EV_A, UART_EV_B, UART_EV_M, 16'd30);
        role[0] = 2'd1; role[1] = 2'd0; role[2] = 2'd1;
        ev[0] = UART_EV_B; ev[1] = UART_EV_A; ev[2] = UART_EV_B;
        p0e[0] = 30; p0e[1] = 51; p0e[2] = 51;
        lshp = {3'd1, 3'd1, 3'd0};
        write_image(256);
        bridge = 3'b001;
        run = 1;
        repeat (60) @(negedge clk);
        for (j = 0; j < 8; j = j + 1) begin exp_q[j] = $random(seed); ref_uart(exp_q[j], 30 + FL, 1); end
        repeat (8 * 11 * (51 + FL) + 400) @(negedge clk);
        if (errc(0) != 0 || errc(1) != 0 || errc(2) != 0) fail("n17 baud bridge: error");
        expect_rx(2, "n17 baud bridge", 8);
        if (!rx_empty[0]) fail("n17 baud bridge: bytes left in engine 0");
        $display("ok  n17: UART at 32 cycles/bit -> bridge -> UART at 53 cycles/bit, 8 bytes, checked by a 3rd engine");
        bridge = 0; per_eng = 0; lshp = 0; sn_sh = 0;

        // ================= idea 3: the interposer (edit rule on the bridge) =================
        // Engine 0 listens to a reference UART on bus lane 0, the bridge hands its bytes to
        // engine 1, which re-sends them on bus lane 1 with the edit applied; engine 2 checks
        // lane 1. Run 0: exact match 'A' -> 'Z'. Run 1: masked match, any byte 0x30-0x3F -> '#'.
        for (n = 0; n < 2; n = n + 1) begin
            load("programs/uart.mem", UART_ROWS, UART_OD, UART_LSB, UART_EV_A, UART_EV_B, UART_EV_M, 16'd30);
            role[0] = 2'd1; role[1] = 2'd0; role[2] = 2'd1;
            ev[0] = UART_EV_B; ev[1] = UART_EV_A; ev[2] = UART_EV_B;
            lshp = {3'd0, 3'd1, 3'd1, 3'd0};
            write_image(256);
            bridge = 4'b0001; edit_en = 1;
            if (n == 0) begin edit_m = 8'h41; edit_k = 8'hFF; edit_r = 8'h5A; end
            else        begin edit_m = 8'h30; edit_k = 8'hF0; edit_r = 8'h23; end
            run = 1;
            repeat (60) @(negedge clk);
            nedit = 0;
            for (j = 0; j < 12; j = j + 1) begin
                b = $random(seed);
                if (j % 3 == 0) b = (n == 0) ? 8'h41 : (8'h30 | (b & 8'h0F));   // every third byte matches
                if (((b ^ edit_m) & edit_k) == 0) begin exp_q[j] = edit_r; nedit = nedit + 1; end
                else exp_q[j] = b;
                ref_uart(b, 30 + FL, 1);
            end
            repeat (12 * 11 * (30 + FL) + 400) @(negedge clk);
            if (errc(0) != 0 || errc(1) != 0 || errc(2) != 0) fail("idea 3 interposer: error");
            expect_rx(2, "idea 3 interposer", 12);
            if (edit_cnt != nedit) begin
                $display("FAIL idea 3: edit count %0d, expected %0d", edit_cnt, nedit); $fatal(1);
            end
        end
        $display("ok  idea 3: interposer: engine 0 listens, the bridge edits ('A'->'Z', then 0x3? -> '#' by mask), engine 1 re-sends, engine 2 checks; 12 bytes x 2, edit count right");
        bridge = 0; edit_en = 0; lshp = 0;

        // ================= idea 2: several listeners identify an unknown signal =================
        // (a) Unknown UART baud. A reference UART talks at an unknown bit time; three MON
        // engines listen at three guesses (40, 60 and 90 cycles per bit) and the probe
        // measures the shortest gap between edges. Exactly one guess decodes every byte with
        // no error, and it is the guess nearest the probe's measurement.
        for (n = 0; n < 3; n = n + 1) begin
            L = (n == 0) ? 41 : (n == 1) ? 59 : 92;
            load("programs/uart.mem", UART_ROWS, UART_OD, UART_LSB, UART_EV_A, UART_EV_B, UART_EV_M, 16'd30);
            role[1] = 2'd2; role[2] = 2'd2; role[3] = 2'd2; ev[1] = UART_EV_M; ev[2] = UART_EV_M; ev[3] = UART_EV_M;
            p0e[1] = 40 - FL; p0e[2] = 60 - FL; p0e[3] = 90 - FL;
            write_image(256);
            run_mask = 4'b1110;
            probe_clr = 1; @(negedge clk); probe_clr = 0;
            run = 1;
            repeat (60) @(negedge clk);
            for (j = 0; j < 6; j = j + 1) ref_uart((j == 0) ? 8'h55 : $random(seed), L, 1);
            repeat (200) @(negedge clk);
            // the host's pick: the guess nearest the shortest measured gap
            gbest = 1;
            if ((probe_gap > 60 ? probe_gap - 60 : 60 - probe_gap) < (probe_gap > 40 ? probe_gap - 40 : 40 - probe_gap)) gbest = 2;
            if ((probe_gap > 90 ? probe_gap - 90 : 90 - probe_gap) < (probe_gap > 60 ? probe_gap - 60 : 60 - probe_gap) && gbest == 2) gbest = 3;
            gsel = 0;
            for (e = 1; e < 4; e = e + 1) begin
                ckeep[e] = (errc(e) == 0 && frames(e) == 6);
                if (ckeep[e]) gsel = (gsel == 0) ? e : -1;
            end
            $display("     baud %0d cycles/bit: probe gap %0d; guess 40: %0d frames %0d errs, 60: %0d/%0d, 90: %0d/%0d",
                     L, probe_gap, frames(1), errc(1), frames(2), errc(2), frames(3), errc(3));
            if (gsel != n + 1) fail("idea 2 baud: not exactly the right guess decoded cleanly");
            if (gbest != n + 1) fail("idea 2 baud: probe measurement points at the wrong guess");
            if (probe_gap < L - 2 || probe_gap > L + 2) fail("idea 2 baud: probe gap is not one bit time");
        end
        $display("ok  idea 2: unknown UART baud (41, 59, 92 cycles/bit) found by 3 listeners at 3 guesses + the edge probe");

        // (b) Unknown protocol. Engine 0 is the unknown device (UART, SPI mode 0 or I2C, as
        // controller); engines 1-3 all watch the same lines as UART, SPI and I2C listeners
        // from one image. Only the listener for the protocol actually on the wire counts every
        // frame with no error. (An independent I2C target in this file ACKs every byte.)
        for (n = 0; n < 3; n = n + 1) begin
            for (i = 0; i < 256; i = i + 1) img[i] = 0;
            $readmemh("programs/ident.mem", img, 0, IDENT_ROWS - 1);
            role[0] = 2'd0; role[1] = 2'd2; role[2] = 2'd2; role[3] = 2'd2;
            per_eng = 1; lshp = 0; bridge = 0; nrzi_v = 0; inv = 0;
            od = 6'b000011; wdt = 16'd4000;
            ent = {IDENT_I2C_BASE[7:0], IDENT_SPI_BASE[7:0], IDENT_UART_BASE[7:0],
                   (n == 0) ? IDENT_UART_BASE[7:0] : (n == 1) ? IDENT_SPI_BASE[7:0] : IDENT_I2C_BASE[7:0]};
            lse = {1'b0, 1'b0, 1'b1, (n == 0) ? 1'b1 : 1'b0};
            ev[0] = (n == 0) ? IDENT_UART_EV_A : (n == 1) ? IDENT_SPI_EV_A : IDENT_I2C_EV_A;
            ev[1] = IDENT_UART_EV_M; ev[2] = IDENT_SPI_EV_M; ev[3] = IDENT_I2C_EV_M;
            p0e[0] = (n == 0) ? 14 : 9; p0e[1] = 14; p0e[2] = 9; p0e[3] = 9;
            write_image(256);
            run_mask = 4'b1111; i2c_tgt = (n == 2);
            run = 1;
            repeat (60) @(negedge clk);
            for (j = 0; j < 6; j = j + 1) begin
                push(0, $random(seed));
                repeat ((n == 0) ? 11 * 16 + 40 : (n == 1) ? 260 : 10) @(negedge clk);
            end
            repeat (3000) @(negedge clk);
            gsel = 0;
            for (e = 1; e < 4; e = e + 1) begin
                ckeep[e] = (errc(e) == 0 && frames(e) == ((n == 2) ? 3 : 6));
                if (ckeep[e]) gsel = (gsel == 0) ? e : -1;
            end
            $display("     %0s on the wire: UART listener %0d frames %0d errs, SPI %0d/%0d, I2C %0d/%0d (device errs %0d)",
                     (n == 0) ? "UART" : (n == 1) ? "SPI" : "I2C",
                     frames(1), errc(1), frames(2), errc(2), frames(3), errc(3), errc(0));
            if (errc(0) != 0) fail("idea 2 protocol: the unknown device itself raised an error");
            if (gsel != n + 1) fail("idea 2 protocol: not exactly the right listener scored clean");
            run = 0; i2c_tgt = 0; ext_pull = 0;
        end
        $display("ok  idea 2: UART vs SPI vs I2C told apart by 3 listeners running different protocols at once");
        per_eng = 0; run_mask = 4'b0111; od = 0;
`endif

        // ---- lemma: exhaustive single-row combinations (4 lanes x 4 ops x 2 owners) ----
        lemma(16'd4, 1'b0, fails_a);
        lemma(16'd3, 1'b0, fails_b);
        if (fails_a != 0) begin $display("FAIL lemma: %0d of 4096 rows failed at P=4", fails_a); $fatal(1); end
        if (fails_b == 0) fail("lemma: P=3 should fail (documented minimum P >= 4)");
        $display("ok  lemma: all 4096 single rows clean at P=4; %0d fail at P=3 (minimum period confirmed)", fails_b);
`ifdef LAB_C
        lemma(16'd4, 1'b1, fails_a);
        if (fails_a != 0) begin $display("FAIL readback lemma: %0d rows failed at P=4", fails_a); $fatal(1); end
        $display("ok  readback lemma: all 4096 rows clean at P=4 with rb set");
        inv = {NL{1'b1}};                                     // N15: every push-pull lane inverted
        lemma(16'd4, 1'b1, fails_a);
        inv = 0;
        if (fails_a != 0) begin $display("FAIL polarity lemma: %0d rows failed at P=4 with rb and inv", fails_a); $fatal(1); end
        $display("ok  polarity lemma: all 4096 rows clean at P=4 with rb set and every push-pull lane inverted");
`endif

        if (run_cycles < 100000) fail("SRAM lockstep: too few running cycles compared");
        $display("sram lockstep: %0d cycles compared (%0d running), SRAM and flop builds identical every cycle",
                 lock_cycles, run_cycles);
        $display("SELFCHECK PASS");
        $finish;
    end

    initial begin
        #2000000000;
        $display("FAIL: timeout");
        $fatal(1);
    end
endmodule
`default_nettype wire
