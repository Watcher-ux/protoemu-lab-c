// Host interface: SPI target, mode 0 (CPOL=0, CPHA=0), MSB first.
// The pins are oversampled in the clk domain (SCK up to about clk/8).
// A frame (CS low) is: command byte, address byte, then data bytes.
//   For every data byte received: wr_stb with (cmd, addr, ptr, wr_data).
//   ptr starts at the address byte and advances by one per data byte.
//   The byte shifted out during data byte k is rd_data(cmd, addr, ptr) as it
//   was one cycle after byte k-1 completed (rd_stb marks the byte handed out,
//   so the top can pop a FIFO only for bytes the host really clocked out).
`default_nettype none

module protoemu_spi (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       sck_pin, csn_pin, mosi_pin,
    output wire       miso,
    output reg  [7:0] cmd,
    output reg  [7:0] addr,
    output reg  [7:0] ptr,
    output reg  [7:0] wr_ptr,       // ptr of the byte in wr_data
    output reg        wr_stb,
    output reg  [7:0] wr_data,
    output reg        rd_stb,       // the byte loaded last time was shifted out completely
    output reg        frame_start,  // address byte just arrived (ptr = addr)
    input  wire [7:0] rd_data
);
    reg [2:0] sck_s, csn_s;
    reg [1:0] mosi_s;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin sck_s <= 3'b000; csn_s <= 3'b111; mosi_s <= 2'b00; end
        else begin
            sck_s <= {sck_s[1:0], sck_pin};
            csn_s <= {csn_s[1:0], csn_pin};
            mosi_s <= {mosi_s[0], mosi_pin};
        end
    wire cs_active = !csn_s[1];
    wire sck_rise = cs_active && sck_s[1] && !sck_s[2];
    wire sck_fall = cs_active && !sck_s[1] && sck_s[2];

    reg [2:0] bitn;
    reg [7:0] sh_in, sh_out;
    reg [1:0] nbytes;          // 0: expecting cmd, 1: expecting addr, 2: data
    reg       load_pending, load_now, loaded_valid;   // load 2 cycles late: a pop lands first
    reg       miso_r;
    assign miso = miso_r;
    wire [7:0] byte_in = {sh_in[6:0], mosi_s[1]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bitn <= 0; sh_in <= 0; sh_out <= 0; nbytes <= 0; cmd <= 0; addr <= 0; ptr <= 0;
            wr_stb <= 0; wr_data <= 0; wr_ptr <= 0; rd_stb <= 0; frame_start <= 0; load_pending <= 0; load_now <= 0;
            loaded_valid <= 0; miso_r <= 0;
        end else begin
            wr_stb <= 0; rd_stb <= 0; frame_start <= 0;
            load_now <= load_pending; load_pending <= 0;
            if (load_now) begin
                sh_out <= rd_data; loaded_valid <= 1;
            end
            if (!cs_active) begin
                bitn <= 0; nbytes <= 0; loaded_valid <= 0; sh_out <= 0;
            end else begin
                if (sck_rise) begin
                    sh_in <= byte_in;
                    bitn <= bitn + 3'd1;
                    if (bitn == 3'd7) begin
                        case (nbytes)
                            2'd0: begin cmd <= byte_in; nbytes <= 2'd1; end
                            2'd1: begin addr <= byte_in; ptr <= byte_in; nbytes <= 2'd2;
                                        frame_start <= 1; load_pending <= 1; end
                            default: begin
                                wr_stb <= 1; wr_data <= byte_in; wr_ptr <= ptr;
                                rd_stb <= loaded_valid;
                                ptr <= ptr + 8'd1; load_pending <= 1;
                            end
                        endcase
                    end
                end
                if (sck_fall) begin
                    miso_r <= sh_out[7];
                    sh_out <= {sh_out[6:0], 1'b0};
                end
            end
        end
    end
endmodule
`default_nettype wire
