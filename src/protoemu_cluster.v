// lab-c: NENG engines, each with its OWN program memory (DEPTH x 48 bits).
// No sharing, no turns: every engine reads its memory through a synchronous
// read (FL = 2), so engines run unrelated programs with no effect on each
// other's timing.
// EXT_MEM = 0: the memories are flip-flops in here (reference model, and the
//   testbench's lockstep twin). EXT_MEM = 1: the memories are outside (one IHP
//   RM_IHPSG13_1P_256x48 SRAM per engine in the top, plan step B5/D1): this module
//   hands out each engine's fetch address on prog_addr and takes the word the
//   SRAM latched at the same clock edge on prog_data. The SRAM's read register
//   is the flop version's dreg, so the engine sees the same word on the same
//   cycle and FL stays 2: no extra wait state.
`default_nettype none

module protoemu_cluster #(
    parameter NENG    = 2,
    parameter DEPTH   = 32,          // rows per engine (power of two, <= 256)
    parameter AW      = 5,           // log2(DEPTH)
    parameter FIFO_AW = 2,
    parameter EXT_MEM = 0            // 1 = program memories outside (SRAM macros)
) (
    input  wire                 clk,
    input  wire                 rst_n,
    // host write port: mem_we has one bit per engine (several = broadcast)
    input  wire [NENG-1:0]      mem_we,
    input  wire [7:0]           mem_waddr,
    input  wire [47:0]          mem_wdata,
    // EXT_MEM = 1: per-engine fetch address out, registered read data in
    output wire [NENG*8-1:0]    prog_addr,
    input  wire [NENG*48-1:0]   prog_data,
    input  wire [NENG-1:0]      run,
    input  wire [NENG*2-1:0]    role,
    input  wire [NENG*16-1:0]   p0, p1, p2, wdt,
    input  wire [NENG*6-1:0]    od,
    input  wire [NENG*6-1:0]    inv,         // N15 lane polarity (push-pull lanes)
    input  wire [NENG*6-1:0]    nrzi,        // N16 NRZI data lanes (push-pull lanes)
    input  wire [NENG-1:0]      lsb_first,
    input  wire [NENG*8-1:0]    errvec, entry,
    input  wire [NENG*6-1:0]    lane_in,
    output wire [NENG*6-1:0]    lane_val, lane_oe,
    input  wire [NENG-1:0]      bridge,      // N17: bridge[e] moves engine e's RX bytes into the TX
                                             // FIFO of engine (e+1) mod NENG, with no host in the loop
    // Interposer edit rule (idea 3): while edit_en, a bridged byte d with
    // (d & edit_k) == (edit_m & edit_k) is replaced by edit_r on its way through.
    input  wire                 edit_en,
    input  wire [7:0]           edit_m, edit_k, edit_r,
    input  wire                 edit_clr,    // clears edit_count
    output reg  [7:0]           edit_count,  // bytes replaced (saturates at 255)
    input  wire [NENG-1:0]      tx_wr,
    input  wire [7:0]           tx_data,
    output wire [NENG-1:0]      tx_full,
    input  wire [NENG-1:0]      rx_rd,
    output wire [NENG*8-1:0]    rx_data,
    output wire [NENG-1:0]      rx_empty,
    output wire [NENG*8-1:0]    pc, err_count, valid_count, err_pc,
    output wire [NENG-1:0]      err_latched, halted,
    output wire [NENG*2-1:0]    err_code,
    output wire [NENG*16-1:0]   err_tick,
    output wire [NENG*3-1:0]    err_lane
);
    // N17 bridge: one byte per cycle from engine e's RX FIFO to the next engine's
    // TX FIFO when the source has a byte and the sink has room. Host accesses to
    // either FIFO take the cycle (the bridge waits), so nothing is lost or doubled.
    wire [NENG-1:0]   fwd, tx_wr_e, rx_rd_e;
    wire [NENG*8-1:0] tx_data_e;
    wire [NENG-1:0]   hit;           // hit[b]: the byte offered to engine b matches the edit rule
    genvar b;
    generate for (b = 0; b < NENG; b = b + 1) begin : br
        localparam integer NX = (b + 1) % NENG;          // sink of this engine's bytes
        localparam integer PV = (b + NENG - 1) % NENG;   // source feeding this engine
        assign fwd[b]           = bridge[b] && !rx_empty[b] && !tx_full[NX] && !tx_wr[NX] && !rx_rd[b];
        assign tx_wr_e[b]       = tx_wr[b] | fwd[PV];
        wire [7:0] src = rx_data[PV*8 +: 8];
        assign hit[b] = edit_en && ((src & edit_k) == (edit_m & edit_k));
        assign tx_data_e[b*8 +: 8] = fwd[PV] ? (hit[b] ? edit_r : src) : tx_data;
        assign rx_rd_e[b]       = rx_rd[b] | fwd[b];
    end endgenerate

    // edits made this cycle: a forwarded byte into engine b that hit the rule
    integer q;
    reg [7:0] nedit;
    always @* begin
        nedit = 8'd0;
        for (q = 0; q < NENG; q = q + 1)
            if (fwd[(q + NENG - 1) % NENG] && hit[q]) nedit = nedit + 8'd1;
    end
    always @(posedge clk or negedge rst_n)
        if (!rst_n) edit_count <= 8'd0;
        else if (edit_clr) edit_count <= 8'd0;
        else if (nedit != 8'd0) edit_count <= (edit_count > 8'd255 - nedit) ? 8'd255 : edit_count + nedit;

    genvar e;
    generate for (e = 0; e < NENG; e = e + 1) begin : eng
        wire [7:0]  a;
        wire [47:0] dreg;
        assign prog_addr[e*8 +: 8] = a;
        if (EXT_MEM) begin : ext
            assign dreg = prog_data[e*48 +: 48];
            if (e == 0) begin : unused_w
                wire _unused = &{1'b0, mem_we, mem_waddr, mem_wdata};
            end
        end else begin : flops
            reg [47:0] mem [0:DEPTH-1];
            reg [47:0] dq;
            always @(posedge clk) begin
                if (mem_we[e]) mem[mem_waddr[AW-1:0]] <= mem_wdata;
                dq <= mem[a[AW-1:0]];
            end
            assign dreg = dq;
        end
        protoemu_engine #(.FIFO_AW(FIFO_AW), .FL(2)) u (
            .clk(clk), .rst_n(rst_n), .run(run[e]),
            .role(role[e*2 +: 2]), .p0(p0[e*16 +: 16]), .p1(p1[e*16 +: 16]), .p2(p2[e*16 +: 16]),
            .od(od[e*6 +: 6]), .inv(inv[e*6 +: 6]), .nrzi(nrzi[e*6 +: 6]), .lsb_first(lsb_first[e]), .errvec(errvec[e*8 +: 8]),
            .entry(entry[e*8 +: 8]), .wdt(wdt[e*16 +: 16]),
            .mem_addr(a), .mem_dout(dreg),
            .lane_in(lane_in[e*6 +: 6]), .lane_val(lane_val[e*6 +: 6]), .lane_oe(lane_oe[e*6 +: 6]),
            .tx_wr(tx_wr_e[e]), .tx_data(tx_data_e[e*8 +: 8]), .tx_full(tx_full[e]),
            .rx_rd(rx_rd_e[e]), .rx_data(rx_data[e*8 +: 8]), .rx_empty(rx_empty[e]),
            .pc(pc[e*8 +: 8]), .err_count(err_count[e*8 +: 8]), .valid_count(valid_count[e*8 +: 8]),
            .err_latched(err_latched[e]), .err_code(err_code[e*2 +: 2]), .err_pc(err_pc[e*8 +: 8]),
            .err_tick(err_tick[e*16 +: 16]), .err_lane(err_lane[e*3 +: 3]), .halted(halted[e]));
    end endgenerate
endmodule
`default_nettype wire
