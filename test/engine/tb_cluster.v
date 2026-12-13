// Differential-test top: a 3-engine lab-c cluster (private program memories,
// FL = 2, loaded by broadcast) on one 6-net wired bus with pull-ups.
`default_nettype none
module tb_cluster (
    input  wire        clk, rst_n, run,
    input  wire        mem_we,
    input  wire [7:0]  mem_waddr,
    input  wire [47:0] mem_wdata,
    input  wire [1:0]  role0, role1, role2,
    input  wire [15:0] p0, p1, p2, wdt,
    input  wire [5:0]  od,
    input  wire        lsb_first,
    input  wire [7:0]  entry, errvec0, errvec1, errvec2,
    input  wire [5:0]  ext_drive0,
    input  wire        tx_wr0, tx_wr1, tx_wr2,
    input  wire [7:0]  tx_data,
    input  wire        rx_rd0, rx_rd1, rx_rd2,
    output wire [5:0]  bus,
    output wire [23:0] pc, err_count, valid_count, err_pc, rx_data,
    output wire [17:0] lane_val, lane_oe,
    output wire [5:0]  err_code,
    output wire [47:0] err_tick,
    output wire [8:0]  err_lane,
    output wire [2:0]  rx_empty, err_latched, halted
);
    wire [5:0] lvl;
    wire [5:0] drv0 = (lane_oe[5:0] & ~lane_val[5:0]) | (lane_oe[11:6] & ~lane_val[11:6]) |
                      (lane_oe[17:12] & ~lane_val[17:12]) | ext_drive0;
    assign lvl = ~drv0;
    assign bus = lvl;
    protoemu_cluster #(.NENG(3), .DEPTH(256), .AW(8), .FIFO_AW(4)) cl (
        .clk(clk), .rst_n(rst_n), .mem_we({3{mem_we}}), .mem_waddr(mem_waddr), .mem_wdata(mem_wdata),
        .run({3{run}}), .role({role2, role1, role0}), .p0({3{p0}}), .p1({3{p1}}), .p2({3{p2}}),
        .wdt({3{wdt}}), .od({3{od}}), .lsb_first({3{lsb_first}}), .errvec({errvec2, errvec1, errvec0}),
        .entry({3{entry}}), .lane_in({3{lvl}}), .lane_val(lane_val), .lane_oe(lane_oe),
        .tx_wr({tx_wr2, tx_wr1, tx_wr0}), .tx_data(tx_data), .tx_full(),
        .rx_rd({rx_rd2, rx_rd1, rx_rd0}), .rx_data(rx_data), .rx_empty(rx_empty),
        .pc(pc), .err_count(err_count), .valid_count(valid_count), .err_pc(err_pc),
        .err_latched(err_latched), .halted(halted), .err_code(err_code), .err_tick(err_tick),
        .err_lane(err_lane));
endmodule
`default_nettype wire
