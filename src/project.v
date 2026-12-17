/*
 * protoemu lab-c: two protocol engines with private programs, 48-bit rows,
 * readback and a per-lane pin map.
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
 *   16-21 lanes 0-5: bits 4:0 pad, bit 7 polarity (N15: inverted at the pin, push-pull only).
 *   0x7E (write): run mask, bit e = run engine e (starts
 *   several engines on the same cycle).
 *   0x7B (read/write): row page, bits 2:0 = row bits 7:5 for command 0x01.
 *   0x7C (read/write): N17 bridge mask, bit e = move engine e's received bytes
 *   straight into the next engine's TX FIFO (bit 0: engine 0 -> 1, bit 1: 1 -> 0).
 * Status (read only, 0x80 + 0x20*e): 0 pc, 1 err_count, 2 valid_count,
 *   3 {err_latched, err_code[1:0], err_lane[2:0], halted, rx_empty}, 4 err_pc,
 *   5-6 err_tick, 7 {tx_full, run}.  0xFF reads the ID byte 0xC2.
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
    localparam NENG = 2, NL = 6;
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

    // ---------------- config registers (32 bytes per engine) ----------------
    reg [7:0] cfg [0:NENG*32-1];
    integer e, i, p;
    integer ce, ci;    // loop variables used only in the clocked config block
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (ce = 0; ce < NENG; ce = ce + 1)
                for (ci = 0; ci < 32; ci = ci + 1)
                    // default map: engine e lanes 0-3 on uio[4e..4e+3], lanes 4-5 on internal nets
                    cfg[ce*32+ci] <= (ci >= 16 && ci < 20) ? (ce*4 + ci - 16) :
                                     (ci >= 20 && ci < 22) ? (24 + ce*2 + ci - 20) : 8'd0;
        end else if (wr_stb && cmd == 8'h02 && wr_ptr == 8'h7E) begin
            for (ce = 0; ce < NENG; ce = ce + 1)      // run mask: start engines together
                cfg[ce*32+13] <= {7'd0, wr_data[ce]};
        end else if (wr_stb && cmd == 8'h02 && !wr_ptr[7] && wr_ptr[6:5] < NENG)
            cfg[{wr_ptr[5], wr_ptr[4:0]}] <= wr_data;
    end

    // ---------------- N17 bridge mask ----------------
    reg [NENG-1:0] bridge;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) bridge <= 0;
        else if (wr_stb && cmd == 8'h02 && wr_ptr == 8'h7C) bridge <= wr_data[NENG-1:0];

    // ---------------- row page (row bits 7:5 for command 0x01) ----------------
    reg [2:0] page;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) page <= 0;
        else if (wr_stb && cmd == 8'h02 && wr_ptr == 8'h7B) page <= wr_data[2:0];

    // ---------------- program rows (private memory per engine) ----------------
    reg [2:0]  bc;
    reg [7:0]  rp;
    reg [1:0]  rsel;          // {broadcast, engine}
    reg [39:0] stage;
    reg [NENG-1:0] mem_we;
    reg [7:0]  mem_waddr;
    reg [47:0] mem_wdata;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bc <= 0; rp <= 0; rsel <= 0; stage <= 0; mem_we <= 0; mem_waddr <= 0; mem_wdata <= 0;
        end else begin
            mem_we <= 0;
            if (frame_start) begin bc <= 0; rp <= {page, addr[4:0]}; rsel <= {addr[7], addr[5]}; end
            else if (wr_stb && cmd == 8'h01) begin
                if (bc == 3'd5) begin
                    mem_we <= rsel[1] ? {NENG{1'b1}} : (2'b01 << rsel[0]);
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
    wire [NENG*NL-1:0] od, inv;
    wire [NENG*8-1:0]  errvec, entry;
    wire [4:0] pad_of [0:NENG*NL-1];
    genvar g, l;
    generate for (g = 0; g < NENG; g = g + 1) begin : cfgw
        assign role[g*2 +: 2]    = cfg[g*32+0][1:0];
        assign p0[g*16 +: 16]    = {cfg[g*32+2], cfg[g*32+1]};
        assign p1[g*16 +: 16]    = {cfg[g*32+4], cfg[g*32+3]};
        assign p2[g*16 +: 16]    = {cfg[g*32+6], cfg[g*32+5]};
        assign od[g*NL +: NL]    = cfg[g*32+7][NL-1:0];
        assign lsb_first[g]      = cfg[g*32+8][0];
        assign errvec[g*8 +: 8]  = cfg[g*32+9];
        assign entry[g*8 +: 8]   = cfg[g*32+10];
        assign wdt[g*16 +: 16]   = {cfg[g*32+12], cfg[g*32+11]};
        assign run[g]            = cfg[g*32+13][0];
        for (l = 0; l < NL; l = l + 1) begin : pm
            assign pad_of[g*NL+l] = cfg[g*32+16+l][4:0];
            assign inv[g*NL+l]    = cfg[g*32+16+l][7];      // N15 lane polarity
        end
    end endgenerate

    wire [NENG*NL-1:0] lane_val, lane_oe;
    reg  [NENG*NL-1:0] lane_in;
    wire [NENG-1:0]   tx_full, rx_empty, err_latched, halted;
    wire [NENG*8-1:0] rx_data, pc, err_count, valid_count, err_pc;
    wire [NENG*2-1:0] err_code;
    wire [NENG*16-1:0] err_tick;
    wire [NENG*3-1:0] err_lane;
    wire [NENG-1:0] tx_wr = (wr_stb && cmd == 8'h04) ? (2'b01 << addr[0]) : 2'b00;
    wire [NENG-1:0] rx_rd = (rd_stb && cmd == 8'h05) ? (2'b01 << addr[0]) : 2'b00;

    // ---------------- program SRAMs: one IHP RM_IHPSG13_1P_256x48 per engine ----------------
    // Single port. Each clock edge it either writes a loader row (engine stopped)
    // or reads the row at the engine's fetch address into its output register,
    // exactly where the flop version's read register sat: same word, same cycle,
    // FL = 2, so every engine still fetches one row per row boundary with no
    // added cycles. Instance names sram0/sram1 are used in src/config.json.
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

    protoemu_cluster #(.NENG(NENG), .DEPTH(DEPTH), .AW(AW), .FIFO_AW(2), .EXT_MEM(1)) cl (
        .clk(clk), .rst_n(rst_n), .mem_we(mem_we), .mem_waddr(mem_waddr), .mem_wdata(mem_wdata),
        .prog_addr(prog_addr), .prog_data(prog_data),
        .bridge(bridge), .run(run), .role(role), .p0(p0), .p1(p1), .p2(p2), .wdt(wdt), .od(od), .inv(inv),
        .lsb_first(lsb_first), .errvec(errvec), .entry(entry),
        .lane_in(lane_in), .lane_val(lane_val), .lane_oe(lane_oe),
        .tx_wr(tx_wr), .tx_data(wr_data), .tx_full(tx_full), .rx_rd(rx_rd), .rx_data(rx_data),
        .rx_empty(rx_empty), .pc(pc), .err_count(err_count), .valid_count(valid_count),
        .err_pc(err_pc), .err_latched(err_latched), .halted(halted), .err_code(err_code),
        .err_tick(err_tick), .err_lane(err_lane));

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
    always @* begin
        for (i = 0; i < NENG*NL; i = i + 1)
            lane_in[i] = level[pad_of[i]];
    end
    assign uio_out = ~pull[7:0];
    assign uio_oe  = drv[7:0];
    assign uo_out  = uo_level;

    // ---------------- register reads ----------------
    wire re = ptr[6:5] < NENG;
    wire ee = ptr[5];
    always @* begin
        rd_data = 8'h00;
        if (cmd == 8'h05)
            rd_data = rx_data[addr[0]*8 +: 8];
        else if (ptr == 8'hFF)
            rd_data = 8'hC2;
        else if (ptr == 8'h7C)
            rd_data = {{(8-NENG){1'b0}}, bridge};
        else if (ptr == 8'h7B)
            rd_data = {5'd0, page};
        else if (!ptr[7] && re)
            rd_data = cfg[{ee, ptr[4:0]}];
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
