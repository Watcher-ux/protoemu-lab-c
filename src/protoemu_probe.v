// Edge-timing probe (idea 2, "several listeners at once to identify unknown
// signals"): watches one pad and keeps the number of edges seen and the
// shortest time between two edges, in clock cycles. On a UART line the
// shortest gap is one bit time, so the host gets the baud directly; the
// engines then run protocol guesses side by side and the host reads which
// guess decodes cleanly. Clear restarts the measurement.
`default_nettype none

module protoemu_probe (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        line,          // pad level (asynchronous)
    output reg  [7:0]  edges,         // saturates at 255
    output reg  [15:0] min_gap        // 0xFFFF until two edges were seen
);
    reg s1, s2, s3;
    reg [15:0] gap;                   // cycles since the last edge
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1 <= 1'b1; s2 <= 1'b1; s3 <= 1'b1;
            gap <= 16'd0; edges <= 8'd0; min_gap <= 16'hFFFF;
        end else begin
            s1 <= line; s2 <= s1; s3 <= s2;
            if (clear) begin
                gap <= 16'd0; edges <= 8'd0; min_gap <= 16'hFFFF;
            end else if (s2 != s3) begin
                if (edges != 8'd0 && gap < min_gap) min_gap <= gap;
                if (edges != 8'hFF) edges <= edges + 8'd1;
                gap <= 16'd1;
            end else if (gap != 16'hFFFF)
                gap <= gap + 16'd1;
        end
    end
endmodule
`default_nettype wire
