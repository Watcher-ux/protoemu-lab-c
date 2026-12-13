// Pure-Verilog self-checking testbench: UART, SPI and I2C round trips on the
// real cluster RTL, three engines (A, B, MON) on one wired bus with pull-ups.
// lab-c adds the readback checks: two-controller arbitration and clock stretching.
// The programs come from the assembler as test/programs/*.mem (run
// asm/gen_mem.py after editing a program). Every check prints FAIL and stops
// with $fatal on the first mismatch; the run ends with "SELFCHECK PASS".
// Run: cd test && make selfcheck
`default_nettype none
`timescale 1ns / 1ps

module tb_selfcheck;
`include "programs/programs.vh"
    localparam NL   = (ROW_BITS == 48) ? 6 : 4;   // lab-c rows carry 6 lanes
    localparam NENG = 3;

    reg clk = 0, rst_n = 0, run = 0;
    always #5 clk = ~clk;

    // configuration (same for all engines except role and error vector)
    reg [1:0]  role [0:NENG-1];
    reg [7:0]  ev   [0:NENG-1];
    reg [15:0] p0;
    reg [NL-1:0] od;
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

    // wired bus: a driven 0 wins, otherwise the pull-up
    reg [NL-1:0] pull;
    reg [NL-1:0] ext_pull = 0;       // an outside device holding lanes low
    integer k;
    always @* begin
        pull = ext_pull;
        for (k = 0; k < NENG; k = k + 1)
            pull = pull | (lane_oe[k*NL +: NL] & ~lane_val[k*NL +: NL]);
    end
    wire [NL-1:0] bus = ~pull;

    // push-pull 0 against push-pull 1 is a wiring bug in a program: flag it
    reg [NL-1:0] hi_drv;
    always @* begin
        hi_drv = 0;
        for (k = 0; k < NENG; k = k + 1)
            hi_drv = hi_drv | (lane_oe[k*NL +: NL] & lane_val[k*NL +: NL]);
    end
    always @(posedge clk)
        if (run && |(hi_drv & pull)) begin
            $display("FAIL: bus contention on lanes %b at %0t", hi_drv & pull, $time);
            $fatal(1);
        end

    protoemu_cluster #(.NENG(NENG), .DEPTH(256), .AW(8), .FIFO_AW(4)) cl (
        .clk(clk), .rst_n(rst_n), .mem_we({`MEMWE_W{mem_we}}), .mem_waddr(mem_waddr), .mem_wdata(mem_wdata),
        .run({NENG{run}}), .role({role[2], role[1], role[0]}), .p0({NENG{p0}}),
        .p1({NENG{16'd1}}), .p2({NENG{16'd1}}), .wdt({NENG{16'd4000}}), .od({NENG{od}}),
        .lsb_first({NENG{lsb}}), .errvec({ev[2], ev[1], ev[0]}), .entry({NENG{8'd0}}),
        .lane_in({NENG{bus}}), .lane_val(lane_val), .lane_oe(lane_oe),
        .tx_wr(tx_wr), .tx_data(tx_data), .tx_full(tx_full), .rx_rd(rx_rd), .rx_data(rx_data),
        .rx_empty(rx_empty), .pc(pc), .err_count(err_count), .valid_count(valid_count),
        .err_pc(err_pc), .err_latched(err_latched), .halted(halted), .err_code(err_code),
        .err_tick(err_tick), .err_lane(err_lane));

    reg [ROW_BITS-1:0] img [0:255];
    integer i, failures = 0;

    task load_and_reset(input [8*32-1:0] file, input integer rows, input [NL-1:0] od_i, input lsb_i,
                        input [7:0] ea, input [7:0] eb, input [7:0] em, input [15:0] p);
        begin
            for (i = 0; i < 256; i = i + 1) img[i] = 0;
            $readmemh(file, img, 0, rows - 1);
            run = 0; rst_n = 0; tx_wr = 0; rx_rd = 0; tx_data = 0;
            role[0] = 2'd0; role[1] = 2'd1; role[2] = 2'd2;
            ev[0] = ea; ev[1] = eb; ev[2] = em;
            p0 = p; od = od_i; lsb = lsb_i;
            @(negedge clk);
            mem_we = 1;
            for (i = 0; i < 256; i = i + 1) begin
                mem_waddr = i; mem_wdata = img[i];
                @(negedge clk);
            end
            mem_we = 0;
            rst_n = 1;
            @(negedge clk);          // one cycle with run=0 loads entry
        end
    endtask

    task push(input integer e, input [7:0] b);
        begin
            tx_wr = 0; tx_wr[e] = 1; tx_data = b;
            @(negedge clk);
            tx_wr = 0;
        end
    endtask

    task expect_rx(input integer e, input [8*16-1:0] what, input integer n, input [8*8-1:0] exp);
        integer j;
        reg [7:0] got;
        begin
            for (j = 0; j < n; j = j + 1) begin
                if (rx_empty[e]) begin
                    $display("FAIL %0s: engine %0d RX empty after %0d of %0d bytes", what, e, j, n);
                    $fatal(1);
                end
                got = rx_data[e*8 +: 8];
                if (got !== exp[(n-1-j)*8 +: 8]) begin
                    $display("FAIL %0s: engine %0d byte %0d = %02h, expected %02h", what, e, j, got,
                             exp[(n-1-j)*8 +: 8]);
                    $fatal(1);
                end
                rx_rd = 0; rx_rd[e] = 1;
                @(negedge clk);
                rx_rd = 0;
            end
            if (!rx_empty[e]) begin
                $display("FAIL %0s: engine %0d has extra RX bytes", what, e);
                $fatal(1);
            end
        end
    endtask

    task expect_clean(input [8*16-1:0] what, input [7:0] frames_b);
        integer e;
        begin
            for (e = 0; e < NENG; e = e + 1)
                if (err_count[e*8 +: 8] != 0) begin
                    $display("FAIL %0s: engine %0d err_count %0d (code %0d pc %0d lane %0d)", what, e,
                             err_count[e*8 +: 8], err_code[e*2 +: 2], err_pc[e*8 +: 8], err_lane[e*3 +: 3]);
                    $fatal(1);
                end
            if (valid_count[8 +: 8] != frames_b) begin
                $display("FAIL %0s: listener counted %0d frames, expected %0d", what,
                         valid_count[8 +: 8], frames_b);
                $fatal(1);
            end
        end
    endtask

    initial begin
        if ($test$plusargs("dump")) begin $dumpfile("tb_selfcheck.fst"); $dumpvars(0, tb_selfcheck); end

        // ---- UART 8N1: A sends, B receives, MON checks ----
        load_and_reset("programs/uart.mem", UART_ROWS, UART_OD, UART_LSB, UART_EV_A, UART_EV_B, UART_EV_M, 16'd9);
        run = 1;
        push(0, 8'h55); push(0, 8'hA3); push(0, 8'h00);
        repeat (1500) @(negedge clk);
        expect_clean("uart", 8'd3);
        expect_rx(1, "uart B", 3, {8'h55, 8'hA3, 8'h00, 40'd0} >> 40);
        expect_rx(2, "uart MON", 3, {8'h55, 8'hA3, 8'h00, 40'd0} >> 40);
        $display("ok  uart: B and MON received 55 a3 00, no errors");

        // ---- SPI mode 0 full duplex: both directions at once, MON sniffs both ----
        load_and_reset("programs/spi_mode0.mem", SPI_MODE0_ROWS, SPI_MODE0_OD, SPI_MODE0_LSB, SPI_MODE0_EV_A,
                       SPI_MODE0_EV_B, SPI_MODE0_EV_M, 16'd9);
        push(1, 8'h11); push(1, 8'hEE);
        push(0, 8'h5A); push(0, 8'hC3);
        run = 1;
        repeat (1500) @(negedge clk);
        expect_clean("spi", 8'd2);
        expect_rx(1, "spi B", 2, {8'h5A, 8'hC3, 48'd0} >> 48);
        expect_rx(0, "spi A", 2, {8'h11, 8'hEE, 48'd0} >> 48);
        expect_rx(2, "spi MON", 4, {8'h5A, 8'h11, 8'hC3, 8'hEE, 32'd0} >> 32);
        $display("ok  spi: 5a c3 one way, 11 ee the other, MON saw both");

        // ---- I2C write with ACK: open-drain SCL/SDA, B acks, MON checks framing ----
        load_and_reset("programs/i2c_write.mem", I2C_WRITE_ROWS, I2C_WRITE_OD, I2C_WRITE_LSB, I2C_WRITE_EV_A,
                       I2C_WRITE_EV_B, I2C_WRITE_EV_M, 16'd9);
        push(0, 8'hA0); push(0, 8'h3C);
        run = 1;
        repeat (2000) @(negedge clk);
        expect_clean("i2c", 8'd1);
        expect_rx(1, "i2c B", 2, {8'hA0, 8'h3C, 48'd0} >> 48);
        expect_rx(2, "i2c MON", 2, {8'hA0, 8'h3C, 48'd0} >> 48);
        $display("ok  i2c: B and MON received a0 3c with ACKs, no errors");

        // ---- negative check: no target, so every byte is NACKed ----
        load_and_reset("programs/i2c_write.mem", I2C_WRITE_ROWS, I2C_WRITE_OD, I2C_WRITE_LSB, I2C_WRITE_EV_A,
                       I2C_WRITE_EV_B, I2C_WRITE_EV_M, 16'd9);
        role[1] = 2'd2;                       // second engine becomes a passive MON: nobody ACKs
        push(0, 8'hA0); push(0, 8'h12);
        run = 1;
        repeat (2000) @(negedge clk);
        if (err_count[7:0] == 0) begin
            $display("FAIL i2c-nack: controller did not flag the missing ACK");
            $fatal(1);
        end
        $display("ok  i2c-nack: controller flagged the missing ACK (err_count %0d, pc %0d)",
                 err_count[7:0], err_pc[7:0]);

        // ---- readback: two role-A controllers on one open-drain line ----
        load_and_reset("programs/arb.mem", ARB_ROWS, ARB_OD, ARB_LSB, ARB_EV_A, ARB_EV_B, ARB_EV_M, 16'd8);
        role[0] = 2'd0; role[1] = 2'd1; role[2] = 2'd0;   // engines 0 and 2 contend, 1 listens
        push(0, 8'h5A); push(2, 8'h59);                    // 0x59 drives 0 where 0x5A releases
        run = 1;
        repeat (400) @(negedge clk);
        if (!halted[0] || !halted[2] || valid_count[7:0] != 0 || valid_count[23:16] != 1) begin
            $display("FAIL arb: halted %b, frames %0d/%0d (expected loser 0, winner 1)",
                     halted, valid_count[7:0], valid_count[23:16]);
            $fatal(1);
        end
        expect_rx(1, "arb B", 1, 8'h59);
        if (|err_count) begin $display("FAIL arb: errors %h", err_count); $fatal(1); end
        $display("ok  arb: the 0x5a controller read back a 0, let go and halted; B got 59");

        // ---- readback: clock stretching (SCL is lane 0) ----
        load_and_reset("programs/i2c_stretch.mem", I2C_STRETCH_ROWS, I2C_STRETCH_OD, I2C_STRETCH_LSB,
                       I2C_STRETCH_EV_A, I2C_STRETCH_EV_B, I2C_STRETCH_EV_M, 16'd8);
        run = 1;
        repeat (100) @(negedge clk);
        ext_pull = 1;                                      // target holds SCL low
        repeat (40) @(negedge clk);
        i = valid_count[7:0];
        repeat (400) @(negedge clk);
        if (valid_count[7:0] != i) begin
            $display("FAIL stretch: %0d clocks completed while SCL was held low", valid_count[7:0] - i);
            $fatal(1);
        end
        ext_pull = 0;
        repeat (400) @(negedge clk);
        if (valid_count[7:0] < i + 10) begin
            $display("FAIL stretch: clock did not resume (%0d -> %0d)", i, valid_count[7:0]);
            $fatal(1);
        end
        $display("ok  stretch: no clock while SCL held low, %0d clocks after release", valid_count[7:0] - i);

        $display("SELFCHECK PASS");
        $finish;
    end

    initial begin
        #5000000;
        $display("FAIL: timeout");
        $fatal(1);
    end
endmodule
`default_nettype wire
