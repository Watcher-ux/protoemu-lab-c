// protoemu engine, lab-c variant (ISA v0.1-W48): 48-bit rows, 6 lanes, a 3-bit
// sync lane and a readback bit (rb: the engine also checks the lanes it drives).
// Ported from lab-b (Dec 17): obs=track (N14, omode 3) and NRZI data lanes (N16).
// Cycle-exact against model/protoemu.py with fetch_latency=FL. In lab-c every
// engine has its own program memory, so FL = 2 (synchronous read).
// Async active-low reset (rst_n); `run` low holds the engine in its reset state (FIFOs excepted)
// synchronously, so the host can stop and restart it.
//
// One engine = PC, current row register, timer, two shift registers (one per
// party), two loop counters, flag, TX/RX FIFOs, error latch, score counters.
// Lane outputs are (val, oe); open-drain lanes never drive high.
`default_nettype none

module protoemu_engine #(
    parameter FIFO_AW = 2,           // FIFO depth = 2**FIFO_AW
    parameter FL      = 2            // fetch latency in cycles (>= 2)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        run,          // 0 = held in reset (synchronous)
    // configuration (host registers)
    input  wire [1:0]  role,         // 0 = A, 1 = B, 2 = MON
    input  wire [15:0] p0, p1, p2,   // period registers (>= 1); P3 is fixed at 1
    input  wire [5:0]  od,           // open-drain lanes
    input  wire [5:0]  inv,          // N15 lane polarity: push-pull lanes are inverted at the pin
                                     // (both directions, readback included); ignored on open-drain lanes
    input  wire [5:0]  nrzi,         // N16 line coding (ported from lab-b): D ops on these push-pull
                                     // lanes are NRZI (0 = transition, 1 = no transition, USB rule);
                                     // constants 0/1 stay raw line states (SE0, J, K)
    input  wire        lsb_first,
    input  wire [7:0]  errvec,
    input  wire [7:0]  entry,
    input  wire [15:0] wdt,          // 0 = watchdog off
    // program memory read port (synchronous read, 1 cycle)
    output wire [7:0]  mem_addr,
    input  wire [47:0] mem_dout,
    // lanes
    input  wire [5:0]  lane_in,      // physical pin levels after the pin map
    output wire [5:0]  lane_val,     // physical level (logical value ^ polarity)
    output reg  [5:0]  lane_oe,
    // host FIFO ports
    input  wire        tx_wr,
    input  wire [7:0]  tx_data,
    output wire        tx_full,
    input  wire        rx_rd,
    output wire [7:0]  rx_data,
    output wire        rx_empty,
    // status
    output reg  [7:0]  pc,
    output reg  [7:0]  err_count,
    output reg  [7:0]  valid_count,
    output reg         err_latched,
    output reg  [1:0]  err_code,
    output reg  [7:0]  err_pc,
    output reg  [15:0] err_tick,
    output reg  [2:0]  err_lane,     // 7 = no lane
    output reg         halted
);
    localparam S_FETCH = 3'd0, S_SYNC = 3'd1, S_EXEC = 3'd2, S_END = 3'd3, S_HALT = 3'd4;
    localparam NOP = 2'd0, C0 = 2'd1, C1 = 2'd2, DAT = 2'd3;
    localparam K_NEXT = 4'd0, K_JMP = 4'd1, K_JNZ0 = 4'd2, K_JNZ1 = 4'd3, K_LDC0 = 4'd4,
               K_LDC1 = 4'd5, K_JF = 4'd6, K_JNF = 4'd7, K_HALT = 4'd8;

    reg [2:0]  state;
    reg [15:0] cnt;
    reg [47:0] row;
    reg [5:0]  s1, s2;
    reg [5:0]  lv;                   // logical lane values (lane_val before polarity)
    wire [5:0] pol = inv & ~od;      // N15: effective polarity, push-pull lanes only
    wire [5:0] nz = nrzi & ~od;      // N16: effective NRZI lanes, push-pull only
    reg  [5:0] nl;                   // N16: logical line level at this lane's last sample or drive
    assign lane_val = lv ^ pol;
    reg [7:0]  sr_a, sr_b;
    reg        inbit_a, inbit_b;
    reg [7:0]  c0, c1;
    reg        flag;
    reg [15:0] tick;

    assign mem_addr = pc;
    wire out_a = lsb_first ? sr_a[0] : sr_a[7];
    wire out_b = lsb_first ? sr_b[0] : sr_b[7];

    // ---------------- row decode ----------------
    function [1:0] op_of(input [47:0] w, input integer i); op_of = w[3*i +: 2]; endfunction
    function       own_of(input [47:0] w, input integer i); own_of = w[3*i + 2]; endfunction
    wire        r_shift  = row[18];
    wire [2:0]  r_slane  = row[21:19];
    wire [1:0]  r_sedge  = row[23:22];
    wire        r_town   = row[24];
    wire [1:0]  r_tsel   = row[26:25];
    wire [1:0]  r_omode  = row[28:27];
    wire [2:0]  r_fifo   = row[31:29];
    wire        r_soft   = row[32];
    wire        r_frame  = row[33];
    wire [3:0]  r_ctl    = row[37:34];
    wire [7:0]  r_tgt    = row[45:38];
    wire        r_nowdt  = row[46];
    wire        r_rb     = row[47];

    function me(input [1:0] rl, input p); me = (rl == {1'b0, p}); endfunction

    wire        i_town     = me(role, r_town);
    wire        needs_sync = (r_sedge != 2'd0) && !i_town && (r_omode != 2'd3);
    wire        f_needs_sync = (mem_dout[23:22] != 2'd0) && !me(role, mem_dout[24]) &&
                               (mem_dout[28:27] != 2'd3);
    wire [15:0] P = (r_tsel == 2'd0) ? p0 : (r_tsel == 2'd1) ? p1 : (r_tsel == 2'd2) ? p2 : 16'd1;
    wire [15:0] half = {1'b0, P[15:1]};
    wire        timed_obs = (r_omode != 2'd0);
    wire [15:0] dur = (i_town || r_omode == 2'd1 || r_omode == 2'd3) ? P :
                      (r_omode == 2'd2) ? half + 16'd1 : 16'd1;
    // obs=track (N14, ported from lab-b): observer re-centres on every sync edge during EXEC
    wire        tracks = (r_omode == 2'd3) && (r_sedge != 2'd0) && !i_town;
    wire        has_sample = i_town || timed_obs || needs_sync;
    wire [15:0] sample_at = (i_town || timed_obs) ? half : 16'd0;

    // ---------------- synchronizer view ----------------
    // cur = value the model calls s2 this cycle; prv = last cycle's.
    // N15: the synchronizer holds physical levels (reset to idle-high); the
    // program sees logical levels, so polarity is applied after it.
    wire [5:0] cur = s1 ^ pol;
    wire [5:0] prv = s2 ^ pol;
    wire [7:0] e_r = {2'b00, cur & ~prv};     // sync lanes 6 and 7: never an edge
    wire [7:0] e_f = {2'b00, ~cur & prv};
    // N16: NRZI view for D captures: 1 = no change since the last sample of the lane
    wire [5:0] dcur = (cur & ~nz) | (~(cur ^ nl) & nz);
    wire sync_hit = ((r_sedge == 2'd1 || r_sedge == 2'd3) && e_r[r_slane]) ||
                    ((r_sedge == 2'd2 || r_sedge == 2'd3) && e_f[r_slane]);

    // ---------------- exec this cycle ----------------
    wire exec_now = (state == S_EXEC) || (state == S_SYNC && sync_hit);
    wire trk_hit  = tracks && (state == S_EXEC) && (cnt != 16'd0) && sync_hit;
    wire trk_rst  = trk_hit && (cnt <= sample_at);
    wire trk_end  = trk_hit && (cnt >  sample_at);
    wire [15:0] ecnt = (state == S_SYNC || trk_rst) ? 16'd0 : cnt;
    wire do_drive  = exec_now && (ecnt == 16'd0);
    wire do_sample = exec_now && has_sample && !trk_end && (ecnt == sample_at);
    wire last      = exec_now && (trk_end || (ecnt + 16'd1 >= dur));

    // sampling: hard mismatch lane (lowest index), soft mismatch, captured bits
    reg        hard_mm, soft_mm, cap_a_v, cap_b_v, cap_a, cap_b, chk, exp_v;
    reg [2:0]  mm_lane;
    integer i;
    always @* begin
        hard_mm = 1'b0; soft_mm = 1'b0; mm_lane = 3'd7;
        cap_a_v = 1'b0; cap_b_v = 1'b0; cap_a = 1'b0; cap_b = 1'b0;
        for (i = 5; i >= 0; i = i - 1) begin
            chk = 1'b0; exp_v = 1'b0;
            if (op_of(row, i) == C0 || op_of(row, i) == C1) begin
                // other party's constant, or our own with readback
                chk = !me(role, own_of(row, i)) || r_rb;
                exp_v = (op_of(row, i) == C1);
            end else if (op_of(row, i) == DAT && r_rb && me(role, own_of(row, i))) begin
                chk = 1'b1;                                   // readback of our data bit
                exp_v = own_of(row, i) ? out_b : out_a;
            end
            if (chk && cur[i] != exp_v) begin
                if (r_soft) soft_mm = 1'b1;
                else begin hard_mm = 1'b1; mm_lane = i[2:0]; end
            end
        end
        // DAT captures: the model processes lanes 0..3 in order, last one wins
        for (i = 0; i < 6; i = i + 1) begin
            if (op_of(row, i) == DAT && r_shift && !me(role, own_of(row, i)) && !hard_mm) begin
                if (own_of(row, i) == 1'b0) begin cap_a_v = 1'b1; cap_a = dcur[i]; end
                else begin cap_b_v = 1'b1; cap_b = dcur[i]; end
            end
        end
    end
    wire sample_err = do_sample && hard_mm;
    wire inbit_a_eff = (do_sample && cap_a_v) ? cap_a : inbit_a;
    wire inbit_b_eff = (do_sample && cap_b_v) ? cap_b : inbit_b;
    wire flag_eff    = (do_sample && r_soft) ? soft_mm : flag;

    // which parties have a DAT lane in this row
    reg dat_a, dat_b;
    always @* begin
        dat_a = 1'b0; dat_b = 1'b0;
        for (i = 0; i < 6; i = i + 1)
            if (op_of(row, i) == DAT) begin
                if (own_of(row, i)) dat_b = 1'b1; else dat_a = 1'b1;
            end
    end

    // ---------------- FIFOs ----------------
    localparam DEPTH = (1 << FIFO_AW);
    reg [7:0] txm [0:DEPTH-1];
    reg [7:0] rxm [0:DEPTH-1];
    reg [FIFO_AW:0] tx_n, rx_n;
    reg [FIFO_AW-1:0] tx_rp, tx_wp, rx_rp, rx_wp;
    assign tx_full  = (tx_n == DEPTH);
    assign rx_empty = (rx_n == 0);
    assign rx_data  = rxm[rx_rp];
    wire [7:0] tx_head = txm[tx_rp];

    // ---------------- END decisions ----------------
    wire end_now = (state == S_END) || (last && !sample_err);
    wire ld   = (r_fifo == 3'd1) || (r_fifo == 3'd2);
    wire ld_p = (r_fifo == 3'd2);
    wire st   = (r_fifo == 3'd3) || (r_fifo == 3'd4);
    wire st_p = (r_fifo == 3'd4);
    wire ld_me = ld && me(role, ld_p);
    wire stall = end_now && ld_me && (tx_n == 0);
    wire st_do = end_now && !stall && st && !me(role, st_p);
    wire ovf   = st_do && (rx_n == DEPTH);
    wire pop   = end_now && !stall && ld_me;
    wire push  = st_do && !ovf;

    wire [7:0] c0_dec = c0 - 8'd1;
    wire [7:0] c1_dec = c1 - 8'd1;
    reg  [7:0] nxt;
    always @* begin
        nxt = pc + 8'd1;
        case (r_ctl)
            K_JMP:  nxt = r_tgt;
            K_JNZ0: if (c0_dec != 0) nxt = r_tgt;
            K_JNZ1: if (c1_dec != 0) nxt = r_tgt;
            K_JF:   if (flag_eff) nxt = r_tgt;
            K_JNF:  if (!flag_eff) nxt = r_tgt;
            default: ;
        endcase
    end

    function [7:0] sh(input [7:0] v, input b, input lsb);
        sh = lsb ? {b, v[7:1]} : {v[6:0], b};
    endfunction
    wire [7:0] sr_a_sh = (r_shift && dat_a) ? sh(sr_a, me(role, 1'b0) ? 1'b0 : inbit_a_eff, lsb_first) : sr_a;
    wire [7:0] sr_b_sh = (r_shift && dat_b) ? sh(sr_b, me(role, 1'b1) ? 1'b0 : inbit_b_eff, lsb_first) : sr_b;

    wire sync_to = (state == S_SYNC) && !sync_hit && (wdt != 16'd0) && !r_nowdt &&
                   (cnt + 16'd1 >= wdt);

    task automatic raise(input [1:0] code, input [2:0] lane);
        begin
            if (!err_latched) begin
                err_latched <= 1'b1; err_code <= code; err_pc <= pc;
                err_tick <= tick; err_lane <= lane;
            end
            if (err_count != 8'hFF) err_count <= err_count + 8'd1;
            pc <= errvec; state <= S_FETCH; cnt <= 16'd0;
        end
    endtask

    // drive values for cycle 0 of EXEC (combinational, so no loop variable
    // lives in a clocked block)
    reg [5:0] drv_val, drv_oe;
    integer d;
    always @* begin
        drv_val = lv; drv_oe = lane_oe;
        for (d = 0; d < 6; d = d + 1) begin
            if (op_of(row, d) != NOP) begin
                if (me(role, own_of(row, d))) begin
                    if (od[d]) begin
                        drv_val[d] = 1'b0;
                        drv_oe[d]  = (op_of(row, d) == C0) ||
                                     (op_of(row, d) == DAT && !(own_of(row, d) ? out_b : out_a));
                    end else begin
                        drv_val[d] = (op_of(row, d) == C1) ||
                                     (op_of(row, d) == DAT && (own_of(row, d) ? out_b : out_a));
                        // N16: an NRZI data bit is a transition (0) or a hold (1)
                        if (op_of(row, d) == DAT && nz[d])
                            drv_val[d] = (own_of(row, d) ? out_b : out_a) ? lv[d] : ~lv[d];
                        drv_oe[d]  = 1'b1;
                    end
                end else
                    drv_oe[d] = 1'b0;
            end
        end
    end

    // N16: lanes this row observes (other party's op) take the sampled level
    reg [5:0] obs_m;
    always @* begin
        obs_m = 6'd0;
        for (d = 0; d < 6; d = d + 1)
            if (op_of(row, d) != NOP && !me(role, own_of(row, d))) obs_m[d] = 1'b1;
    end
    wire [5:0] own_m = drv_oe & ~obs_m;   // lanes this engine drives in this row
    wire [5:0] nl_drv = do_drive  ? ((nl & ~own_m) | (drv_val & own_m)) : nl;
    wire [5:0] nl_nxt = do_sample ? ((nl_drv & ~obs_m) | (cur & obs_m)) : nl_drv;

    // FIFO storage: no reset needed (pointers and counts are reset)
    always @(posedge clk) begin
        if (tx_wr && !tx_full) txm[tx_wp] <= tx_data;
        if (push) rxm[rx_wp] <= st_p ? sr_b_sh : sr_a_sh;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_FETCH; cnt <= 0; pc <= 8'd0; row <= 0;  // entry is loaded while run=0 (no async load of a variable)
            s1 <= 6'h3F; s2 <= 6'h3F; lv <= 6'h3F; lane_oe <= 6'h00; nl <= 6'h3F;
            sr_a <= 0; sr_b <= 0; inbit_a <= 0; inbit_b <= 0; c0 <= 0; c1 <= 0; flag <= 0;
            err_count <= 0; valid_count <= 0; err_latched <= 0; err_code <= 0; err_pc <= 0;
            err_tick <= 0; err_lane <= 3'd7; halted <= 0; tick <= 0;
            tx_n <= 0; rx_n <= 0; tx_rp <= 0; tx_wp <= 0; rx_rp <= 0; rx_wp <= 0;
        end else if (!run) begin
            state <= S_FETCH; cnt <= 0; pc <= entry; row <= 0;
            s1 <= 6'h3F; s2 <= 6'h3F; lv <= 6'h3F; lane_oe <= 6'h00; nl <= 6'h3F;
            sr_a <= 0; sr_b <= 0; inbit_a <= 0; inbit_b <= 0; c0 <= 0; c1 <= 0; flag <= 0;
            err_count <= 0; valid_count <= 0; err_latched <= 0; err_code <= 0; err_pc <= 0;
            err_tick <= 0; err_lane <= 3'd7; halted <= 0; tick <= 0;
            // FIFOs keep their contents while stopped: the host can preload TX
            if (tx_wr && !tx_full) tx_wp <= tx_wp + 1'b1;
            if (rx_rd && !rx_empty) rx_rp <= rx_rp + 1'b1;
            tx_n <= tx_n + (tx_wr && !tx_full);
            rx_n <= rx_n - (rx_rd && !rx_empty);
        end else begin
            tick <= tick + 16'd1;
            s1 <= lane_in; s2 <= s1;

            // host side of the FIFOs (count updates merged below)
            if (tx_wr && !tx_full) tx_wp <= tx_wp + 1'b1;
            if (rx_rd && !rx_empty) rx_rp <= rx_rp + 1'b1;
            tx_n <= tx_n + (tx_wr && !tx_full) - pop;
            rx_n <= rx_n + push - (rx_rd && !rx_empty);

            // drives (cycle 0 of EXEC), applied even if this cycle errors
            if (do_drive) begin
                lv <= drv_val;
                lane_oe  <= drv_oe;
            end
            // N16 line level per lane: drivers take what they drive, observers what they sample
            nl <= nl_nxt;
            if (do_sample && cap_a_v) inbit_a <= cap_a;
            if (do_sample && cap_b_v) inbit_b <= cap_b;
            if (do_sample && r_soft)  flag <= soft_mm;

            case (state)
                S_HALT: ;
                S_FETCH: begin
                    if (cnt == FL - 1) begin
                        row <= mem_dout; cnt <= 0;
                        state <= f_needs_sync ? S_SYNC : S_EXEC;
                    end else
                        cnt <= cnt + 16'd1;
                end
                default: begin
                    if (state == S_SYNC && !sync_hit) begin
                        if (sync_to) raise(2'd2, r_slane);
                        else cnt <= cnt + 16'd1;
                    end else if (sample_err) begin
                        raise(2'd1, mm_lane);
                    end else if (exec_now && !last) begin
                        state <= S_EXEC; cnt <= ecnt + 16'd1;
                    end else if (end_now) begin
                        if (stall) begin
                            state <= S_END;
                        end else if (ovf) begin
                            raise(2'd3, 3'd7);
                        end else begin
                            sr_a <= sr_a_sh;
                            sr_b <= sr_b_sh;
                            if (pop) begin
                                if (ld_p) sr_b <= tx_head; else sr_a <= tx_head;
                                tx_rp <= tx_rp + 1'b1;
                            end
                            if (push) rx_wp <= rx_wp + 1'b1;
                            if (r_frame && valid_count != 8'hFF) valid_count <= valid_count + 8'd1;
                            if (r_ctl == K_JNZ0) c0 <= c0_dec;
                            if (r_ctl == K_JNZ1) c1 <= c1_dec;
                            if (r_ctl == K_LDC0) c0 <= r_tgt;
                            if (r_ctl == K_LDC1) c1 <= r_tgt;
                            if (r_ctl == K_HALT) begin
                                state <= S_HALT; halted <= 1'b1;
                            end else begin
                                pc <= nxt; state <= S_FETCH; cnt <= 0;
                            end
                        end
                    end
                end
            endcase
        end
    end
endmodule
`default_nettype wire
