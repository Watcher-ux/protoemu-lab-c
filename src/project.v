/*
 * protoemu lab-c: four protocol engines, each with its own 256-row SRAM program,
 * 48-bit rows, readback, a per-lane pin map, the engine-to-engine bridge with an
 * edit rule (interposer) and an edge-timing probe.
 * Copyright (c) 2026 Ansh Choubey
 * SPDX-License-Identifier: Apache-2.0
 *
 * Pins
 *   ui_in[0] SCK, ui_in[1] CS_n, ui_in[2] MOSI   host SPI target (mode 0, SCK <= clk/8)
 *   uo_out[0] MISO
 *   everything else is a pad any engine lane can be mapped to.
 * Pad numbers for the pin map: 0-7 uio[0..7] (bidirectional, open-drain or push-pull),
 *   8-15 ui_in[0..7] (input only), 16-23 uo_out[0..7] (output; 16 is MISO and
 *   ignores engines), 24-31 internal nets n0-n7 (pull-up, not on pins: loopback).
 * Host commands (byte 0 = command, byte 1 = address, then data):
 *   0x01 write program rows, 6 bytes per row, little-endian.
 *        address = {broadcast, engine[1:0], row[4:0]}; broadcast writes every engine.
 *        Row bits 7:5 come from the row page register 0x7B, so 256 rows per engine.
 *        Rows are written only while that engine is stopped (its SRAM's one port
 *        is then free); a row write to a running engine is ignored.
 *   0x02 write registers from <addr>     0x03 read registers from <addr>
 *   0x04 push bytes to engine <addr> TX FIFO     0x05 pop bytes from engine <addr> RX FIFO
 * Registers (engine e at 0x20*e): 0 role, 1-2 P0, 3-4 P1, 5-6 P2, 7 open-drain mask
 *   (6 lanes), 8 lsb_first, 9 errvec, 10 entry, 11-12 watchdog, 13 bit0 run,
 *   15 NRZI lane mask (N16, bits 5:0: D ops on these push-pull lanes are NRZI-coded both ways),
 *   16-21 lanes 0-5: bits 4:0 pad, bit 7 polarity (N15: inverted at the pin, push-pull only).
 *   0x7E (write): run mask, bit e = run engine e (starts
 *   several engines on the same cycle).
 *   0x77 (read/write): probe pad (bits 4:0); a write also clears the probe.
 *   0x78, 0x79, 0x7A (read/write): edit rule match byte, compare mask, replacement byte.
 *   0x7B (read/write): row page, bits 2:0 = row bits 7:5 for command 0x01.
 *   0x7C (read/write): N17 bridge mask, bit e = move engine e's received bytes
 *   straight into the next engine's TX FIFO (bit e: engine e -> e+1 mod 4). Bit 7 turns the
 *   edit rule on (interposer, idea 3): a bridged byte d with (d & mask) == (match & mask)
 *   goes out as the replacement byte. A write also clears the edit count.
 * Status (read only, 0x80 + 0x20*e): 0 pc, 1 err_count, 2 valid_count,
 *   3 {err_latched, err_code[1:0], err_lane[2:0], halted, rx_empty}, 4 err_pc,
 *   5-6 err_tick, 7 {tx_full, run}.  0xF8 probe edge count, 0xF9-0xFA probe shortest gap
 *   between edges in cycles (0xFFFF = fewer than 2 edges), 0xFB edit count. 0xFF reads the
 *   ID byte 0xC2.
 */

`default_nettype none

module tt_um_watcher_protoemu_c (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);
    localparam NENG = 4, NL = 6;
    localparam DEPTH = 256, AW = 8;   // one IHP 256x48 SRAM per engine (plan B5/D1)

    // ---------------- host SPI ----------------
    wire [7:0] cmd, addr, ptr, wr_ptr, wr_data;
    wire wr_stb, rd_stb, frame_start;
    reg  [7:0] rd_data;
    wire miso;
    protoemu_spi spi (.clk(clk), .rst_n(rst_n), .sck_pin(ui_in[0]), .csn_pin(ui_in[1]),
        .mosi_pin(ui_in[2]), .miso(miso), .cmd(cmd), .addr(addr), .ptr(ptr), .wr_ptr(wr_ptr),
        .wr_stb(wr_stb), .wr_data(wr_data), .rd_stb(rd_stb), .frame_start(frame_start),
        .rd_data(rd_data));

    // ---------------- config registers (22 bytes per engine, at e*32 + 0..21) ----------------
    // Bytes 22-31 of each engine's block are not built: writes are ignored and reads return 0
    // (Dec 18 layout fix: they cost about 320 flops and a wide read mux that nothing used).
    localparam NCFG = 22;
    reg [7:0] cfg [0:NENG*NCFG-1];   // engine e byte i at e*NCFG + i
    integer e, i, p;
    integer ce, ci;    // loop variables used only in the clocked config block
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (ce = 0; ce < NENG; ce = ce + 1)
                for (ci = 0; ci < NCFG; ci = ci + 1)
                    // default map: engines 0-1 lanes 0-3 on uio[4e..4e+3], lanes 4-5 on internal
                    // nets n0-n3; engines 2-3 all lanes on internal nets n4-n7
                    cfg[ce*NCFG+ci] <= (ci >= 16 && ci < 20 && ce < 2) ? (ce*4 + ci - 16) :
                                     (ci >= 20 && ci < 22 && ce < 2) ? (24 + ce*2 + ci - 20) :
                                     (ci >= 16 && ci < 22) ? (28 + (ci - 16) % 4) : 8'd0;
        end else if (wr_stb && cmd == 8'h02 && wr_ptr == 8'h7E) begin
            for (ce = 0; ce < NENG; ce = ce + 1)      // run mask: start engines together
                cfg[ce*NCFG+13] <= {7'd0, wr_data[ce]};
        end else if (wr_stb && cmd == 8'h02 && !wr_ptr[7] && wr_ptr[6:5] < NENG && wr_ptr[4:0] < NCFG)
            cfg[wr_ptr[6:5]*NCFG + wr_ptr[4:0]] <= wr_data;
    end

    // ---------------- N17 bridge mask, edit rule (idea 3), probe pad (idea 2) ----------------
    reg [NENG-1:0] bridge;
    reg            edit_en;
    reg [7:0]      edit_m, edit_k, edit_r;
    reg [4:0]      probe_pad;
    wire g_wr = wr_stb && cmd == 8'h02;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            bridge <= 0; edit_en <= 1'b0; edit_m <= 8'd0; edit_k <= 8'd0; edit_r <= 8'd0; probe_pad <= 5'd0;
        end else if (g_wr) begin
            if (wr_ptr == 8'h7C) begin bridge <= wr_data[NENG-1:0]; edit_en <= wr_data[7]; end
            if (wr_ptr == 8'h78) edit_m <= wr_data;
            if (wr_ptr == 8'h79) edit_k <= wr_data;
            if (wr_ptr == 8'h7A) edit_r <= wr_data;
            if (wr_ptr == 8'h77) probe_pad <= wr_data[4:0];
        end
    wire edit_clr  = g_wr && wr_ptr == 8'h7C;
    wire probe_clr = g_wr && wr_ptr == 8'h77;

    // ---------------- row page (row bits 7:5 for command 0x01) ----------------
    reg [2:0] page;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) page <= 0;
        else if (wr_stb && cmd == 8'h02 && wr_ptr == 8'h7B) page <= wr_data[2:0];

    // ---------------- program rows (private memory per engine) ----------------
    reg [2:0]  bc;
    reg [7:0]  rp;
    reg [2:0]  rsel;          // {broadcast, engine[1:0]}
    reg [39:0] stage;
    reg [NENG-1:0] mem_we;
    reg [7:0]  mem_waddr;
    reg [47:0] mem_wdata;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bc <= 0; rp <= 0; rsel <= 0; stage <= 0; mem_we <= 0; mem_waddr <= 0; mem_wdata <= 0;
        end else begin
            mem_we <= 0;
            if (frame_start) begin bc <= 0; rp <= {page, addr[4:0]}; rsel <= {addr[7], addr[6:5]}; end
            else if (wr_stb && cmd == 8'h01) begin
                if (bc == 3'd5) begin
                    mem_we <= rsel[2] ? {NENG{1'b1}} : (4'b0001 << rsel[1:0]);
                    mem_waddr <= rp; mem_wdata <= {wr_data, stage};
                    rp <= rp + 8'd1; bc <= 0;
                end else begin
                    stage[bc*8 +: 8] <= wr_data; bc <= bc + 3'd1;
                end
            end
        end
    end

    // ---------------- engines ----------------
    wire [NENG-1:0]    run, lsb_first;
    wire [NENG*2-1:0]  role;
    wire [NENG*16-1:0] p0, p1, p2, wdt;
    wire [NENG*NL-1:0] od, inv, nrzi;
    wire [NENG*8-1:0]  errvec, entry;
    wire [4:0] pad_of [0:NENG*NL-1];
    genvar g, l;
    generate for (g = 0; g < NENG; g = g + 1) begin : cfgw
        assign role[g*2 +: 2]    = cfg[g*NCFG+0][1:0];
        assign p0[g*16 +: 16]    = {cfg[g*NCFG+2], cfg[g*NCFG+1]};
        assign p1[g*16 +: 16]    = {cfg[g*NCFG+4], cfg[g*NCFG+3]};
        assign p2[g*16 +: 16]    = {cfg[g*NCFG+6], cfg[g*NCFG+5]};
        assign od[g*NL +: NL]    = cfg[g*NCFG+7][NL-1:0];
        assign lsb_first[g]      = cfg[g*NCFG+8][0];
        assign errvec[g*8 +: 8]  = cfg[g*NCFG+9];
        assign entry[g*8 +: 8]   = cfg[g*NCFG+10];
        assign wdt[g*16 +: 16]   = {cfg[g*NCFG+12], cfg[g*NCFG+11]};
        assign run[g]            = cfg[g*NCFG+13][0];
        assign nrzi[g*NL +: NL]  = cfg[g*NCFG+15][NL-1:0];  // N16 NRZI data lanes
        for (l = 0; l < NL; l = l + 1) begin : pm
            assign pad_of[g*NL+l] = cfg[g*NCFG+16+l][4:0];
            assign inv[g*NL+l]    = cfg[g*NCFG+16+l][7];      // N15 lane polarity
        end
    end endgenerate

    wire [NENG*NL-1:0] lane_val, lane_oe;
    reg  [NENG*NL-1:0] lane_in;
    wire [NENG-1:0]   tx_full, rx_empty, err_latched, halted;
    wire [NENG*8-1:0] rx_data, pc, err_count, valid_count, err_pc;
    wire [NENG*2-1:0] err_code;
    wire [NENG*16-1:0] err_tick;
    wire [NENG*3-1:0] err_lane;
    wire [NENG-1:0] tx_wr = (wr_stb && cmd == 8'h04) ? (4'b0001 << addr[1:0]) : 4'b0000;
    wire [NENG-1:0] rx_rd = (rd_stb && cmd == 8'h05) ? (4'b0001 << addr[1:0]) : 4'b0000;

    // ---------------- program SRAMs: one IHP RM_IHPSG13_1P_256x48 per engine ----------------
    // Single port. Each clock edge it either writes a loader row (engine stopped)
    // or reads the row at the engine's fetch address into its output register,
    // exactly where the flop version's read register sat: same word, same cycle,
    // FL = 2, so every engine still fetches one row per row boundary with no
    // added cycles. Instance names sram0-sram3 are used in src/config.json.
    wire [NENG*8-1:0]  prog_addr;
    wire [NENG*48-1:0] prog_data;
    wire [NENG-1:0]    sw = mem_we & ~run;   // row writes only to stopped engines
    reg men_q;                               // macro enabled out of reset (registered)
    always @(posedge clk) men_q <= rst_n;

    RM_IHPSG13_1P_256x48_c2_bm_bist sram0 (
        .A_CLK(clk), .A_MEN(men_q), .A_WEN(sw[0]), .A_REN(~sw[0]),
        .A_ADDR(sw[0] ? mem_waddr : prog_addr[7:0]), .A_DIN(mem_wdata), .A_DLY(1'b1),
        .A_DOUT(prog_data[47:0]), .A_BM({48{1'b1}}),
        .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
        .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(48'd0), .A_BIST_BM(48'd0));
    RM_IHPSG13_1P_256x48_c2_bm_bist sram1 (
        .A_CLK(clk), .A_MEN(men_q), .A_WEN(sw[1]), .A_REN(~sw[1]),
        .A_ADDR(sw[1] ? mem_waddr : prog_addr[15:8]), .A_DIN(mem_wdata), .A_DLY(1'b1),
        .A_DOUT(prog_data[95:48]), .A_BM({48{1'b1}}),
        .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
        .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(48'd0), .A_BIST_BM(48'd0));
    RM_IHPSG13_1P_256x48_c2_bm_bist sram2 (
        .A_CLK(clk), .A_MEN(men_q), .A_WEN(sw[2]), .A_REN(~sw[2]),
        .A_ADDR(sw[2] ? mem_waddr : prog_addr[23:16]), .A_DIN(mem_wdata), .A_DLY(1'b1),
        .A_DOUT(prog_data[143:96]), .A_BM({48{1'b1}}),
        .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
        .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(48'd0), .A_BIST_BM(48'd0));
    RM_IHPSG13_1P_256x48_c2_bm_bist sram3 (
        .A_CLK(clk), .A_MEN(men_q), .A_WEN(sw[3]), .A_REN(~sw[3]),
        .A_ADDR(sw[3] ? mem_waddr : prog_addr[31:24]), .A_DIN(mem_wdata), .A_DLY(1'b1),
        .A_DOUT(prog_data[191:144]), .A_BM({48{1'b1}}),
        .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
        .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(48'd0), .A_BIST_BM(48'd0));

    protoemu_cluster #(.NENG(NENG), .DEPTH(DEPTH), .AW(AW), .FIFO_AW(2), .EXT_MEM(1)) cl (
        .clk(clk), .rst_n(rst_n), .mem_we(mem_we), .mem_waddr(mem_waddr), .mem_wdata(mem_wdata),
        .prog_addr(prog_addr), .prog_data(prog_data),
        .bridge(bridge), .run(run), .role(role), .p0(p0), .p1(p1), .p2(p2), .wdt(wdt), .od(od), .inv(inv), .nrzi(nrzi),
        .edit_en(edit_en), .edit_m(edit_m), .edit_k(edit_k), .edit_r(edit_r), .edit_clr(edit_clr),
        .edit_count(edit_count),
        .lsb_first(lsb_first), .errvec(errvec), .entry(entry),
        .lane_in(lane_in), .lane_val(lane_val), .lane_oe(lane_oe),
        .tx_wr(tx_wr), .tx_data(wr_data), .tx_full(tx_full), .rx_rd(rx_rd), .rx_data(rx_data),
        .rx_empty(rx_empty), .pc(pc), .err_count(err_count), .valid_count(valid_count),
        .err_pc(err_pc), .err_latched(err_latched), .halted(halted), .err_code(err_code),
        .err_tick(err_tick), .err_lane(err_lane));

    wire [7:0] edit_count;

    // ---------------- pin map ----------------
    // Every pad is a wired net: low if any lane mapped to it pulls low.
    reg [31:0] pull, drv;
    always @* begin
        pull = 32'd0; drv = 32'd0;
        for (p = 0; p < 32; p = p + 1)
            for (i = 0; i < NENG*NL; i = i + 1)
                if (pad_of[i] == p[4:0]) begin
                    pull[p] = pull[p] | (lane_oe[i] & ~lane_val[i]);
                    drv[p]  = drv[p]  | lane_oe[i];
                end
    end
    wire [7:0]  uo_level = {~pull[23:17], miso};
    wire [31:0] level = {~pull[31:24], uo_level, ui_in, uio_in};

    // ---------------- edge-timing probe (idea 2) ----------------
    wire [7:0]  probe_edges;
    wire [15:0] probe_gap;
    protoemu_probe probe (.clk(clk), .rst_n(rst_n), .clear(probe_clr), .line(level[probe_pad]),
        .edges(probe_edges), .min_gap(probe_gap));
    always @* begin
        for (i = 0; i < NENG*NL; i = i + 1)
            lane_in[i] = level[pad_of[i]];
    end
    assign uio_out = ~pull[7:0];
    assign uio_oe  = drv[7:0];
    assign uo_out  = uo_level;

    // ---------------- register reads ----------------
    wire re = ptr[6:5] < NENG;
    wire [1:0] ee = ptr[6:5];
    always @* begin
        rd_data = 8'h00;
        if (cmd == 8'h05)
            rd_data = rx_data[addr[1:0]*8 +: 8];
        else if (ptr == 8'hFF)
            rd_data = 8'hC2;
        else if (ptr == 8'h7C)
            rd_data = {edit_en, {(7-NENG){1'b0}}, bridge};
        else if (ptr == 8'h77) rd_data = {3'd0, probe_pad};
        else if (ptr == 8'h78) rd_data = edit_m;
        else if (ptr == 8'h79) rd_data = edit_k;
        else if (ptr == 8'h7A) rd_data = edit_r;
        else if (ptr == 8'hF8) rd_data = probe_edges;
        else if (ptr == 8'hF9) rd_data = probe_gap[7:0];
        else if (ptr == 8'hFA) rd_data = probe_gap[15:8];
        else if (ptr == 8'hFB) rd_data = edit_count;
        else if (ptr == 8'h7B)
            rd_data = {5'd0, page};
        else if (!ptr[7] && re && ptr[4:0] < NCFG)
            rd_data = cfg[ee*NCFG + ptr[4:0]];
        else if (ptr[7] && re)
            case (ptr[3:0])
                4'd0: rd_data = pc[ee*8 +: 8];
                4'd1: rd_data = err_count[ee*8 +: 8];
                4'd2: rd_data = valid_count[ee*8 +: 8];
                4'd3: rd_data = {err_latched[ee], err_code[ee*2 +: 2], err_lane[ee*3 +: 3],
                                 halted[ee], rx_empty[ee]};
                4'd4: rd_data = err_pc[ee*8 +: 8];
                4'd5: rd_data = err_tick[ee*16 +: 8];
                4'd6: rd_data = err_tick[ee*16 + 8 +: 8];
                4'd7: rd_data = {6'd0, tx_full[ee], run[ee]};
                default: ;
            endcase
    end

    wire _unused = &{ena, drv[31:8], 1'b0};
endmodule
`default_nettype wire
