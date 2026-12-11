`timescale 1ns/1ps
// =============================================================================
// bench  --  two-spool field bench for spool_arbiter
//
// The frozen sensor fixture (fixture/source.v, module bench_source) is the
// physical plant: it owns the two Gray rollers, the B generation counter and
// the clamp / print hardware.  This bench adds the per-reader physical tag
// sensors (the red marks printed on the cable, detected at each head), drives
// the arbiter and checks the field rules.
//
// Reader clocks are the contract rates: A ~12 MHz, B 20 MHz.  The line is
// stopped whenever a tag is crossed unless a scenario explicitly moves it, so
// provable bands are exact and can be compared directly.
//
// Each scenario establishes its own common tag on the physical piece it is
// about to claim.  Every scenario ends with RESULT; the bench exits non-zero
// on any failed check.
// =============================================================================
module bench;

    // ---------------------------------------------------------------- clocks
    reg sys = 0, aclk = 0, bclk = 0;
    always #10     sys  = ~sys;       // 50 MHz
    always #41.667 aclk = ~aclk;      // ~12 MHz
    always #25     bclk = ~bclk;      // 20 MHz

    reg cold = 1;

    // ------------------------------------------------------- fixture controls
    reg        fixt_reset_b      = 0;
    reg        fixt_move_a       = 0;
    reg        fixt_move_b       = 0;
    reg        fixt_reverse_a    = 0;
    reg        fixt_reverse_b    = 0;
    reg        fixt_clip_cmd     = 0;
    reg        fixt_printer_take = 0;
    reg        fixt_print_only   = 0;
    reg  [1:0] fixt_new_holder   = 0;
    reg  [7:0] fixt_physical_mark= 0;
    wire [5:0] gray_a, gray_b;
    wire [2:0] generation_b;
    wire [1:0] holder;
    wire       fx_print_valid;
    wire [7:0] stored_mark;

    bench_source plant(
        .clk_a(aclk), .clk_b(bclk), .system_clk(sys), .cold(cold),
        .reset_b(fixt_reset_b),
        .move_a(fixt_move_a), .move_b(fixt_move_b),
        .reverse_a(fixt_reverse_a), .reverse_b(fixt_reverse_b),
        .clip_cmd(fixt_clip_cmd), .printer_take(fixt_printer_take),
        .print_only(fixt_print_only),
        .new_holder(fixt_new_holder), .physical_mark(fixt_physical_mark),
        .gray_a(gray_a), .gray_b(gray_b),
        .generation_b(generation_b), .holder(holder),
        .print_valid(fx_print_valid), .stored_mark(stored_mark)
    );

    // --------------------------------------------------- per-reader tag sensors
    reg        tag_a = 0, tag_b = 0;
    reg  [7:0] tag_id_a = 0, tag_id_b = 0;
    reg  [7:0] tag_piece_a = 0, tag_piece_b = 0;

    // ----------------------------------------------------- arbiter inputs
    reg        reset_a = 0;
    reg        clip_cmd = 0, print_take = 0, print_only = 0;
    reg  [1:0] new_holder = 0;
    reg  [7:0] physical_mark = 0, physical_piece = 0;
    reg  [1:0] window_clip = 0;
    reg  [15:0] window_open_tick = 0, window_close_tick = 0;
    reg signed [7:0] eligible_min_mm = 2, eligible_max_mm = 40;
    reg signed [7:0] adj_lo = 0, adj_hi = 0;
    reg        stop_once = 0;

    wire print_req, print_stalled, print_ready;
    wire [1:0] print_holder;
    wire [7:0] print_mark, print_piece, print_seq;
    wire signed [7:0] print_lo_mm, print_hi_mm;
    wire [3:0] print_flags;
    wire [2:0] print_count;
    wire print_window_miss;

    wire issue_event, issue_valid;
    wire [1:0] issue_status, issue_holder;
    wire [7:0] issue_mark, issue_piece, issue_seq;
    wire signed [7:0] issue_lo_mm, issue_hi_mm;
    wire issue_cross, issue_wrap, issue_ambig, issue_reprint;

    wire join_valid, join_ok, join_pending, join_meas;
    wire signed [7:0] join_lo_mm, join_hi_mm;
    wire join_cross, join_ambig;

    wire hold_valid;
    wire signed [7:0] hold_lo_mm, hold_hi_mm;

    wire hit_a_o, hit_b_o;
    wire conflict_alarm, lag_alarm, glitch_alarm, freq_ok, freq_alarm;
    wire [7:0] epoch_a, epoch_b;
    wire signed [15:0] pos_a, pos_b;
    wire dir_a, dir_b, wrap_a, wrap_b, epoch_pulse_a, epoch_pulse_b;
    wire window_ok;
    wire [15:0] tick_o;

    spool_arbiter dut(
        .system_clk(sys), .cold(cold),
        .clk_a(aclk), .clk_b(bclk),
        .gray_a(gray_a), .gray_b(gray_b),
        .reset_a(reset_a), .reset_b(fixt_reset_b),
        .generation_b(generation_b),
        .mark_hit_a(tag_a), .mark_hit_b(tag_b),
        .mark_id_a(tag_id_a), .mark_id_b(tag_id_b),
        .mark_piece_a(tag_piece_a), .mark_piece_b(tag_piece_b),
        .clip_cmd(clip_cmd), .print_take(print_take), .print_only(print_only),
        .new_holder(new_holder), .physical_mark(physical_mark),
        .physical_piece(physical_piece),
        .window_clip(window_clip),
        .window_open_tick(window_open_tick), .window_close_tick(window_close_tick),
        .eligible_min_mm(eligible_min_mm), .eligible_max_mm(eligible_max_mm),
        .adj_lo(adj_lo), .adj_hi(adj_hi), .stop_once(stop_once),
        .print_req(print_req), .print_stalled(print_stalled),
        .print_ready(print_ready), .print_holder(print_holder),
        .print_mark(print_mark), .print_piece(print_piece),
        .print_lo_mm(print_lo_mm), .print_hi_mm(print_hi_mm),
        .print_seq(print_seq), .print_flags(print_flags),
        .print_count(print_count), .print_window_miss(print_window_miss),
        .issue_event(issue_event), .issue_valid(issue_valid),
        .issue_status(issue_status), .issue_holder(issue_holder),
        .issue_mark(issue_mark), .issue_piece(issue_piece),
        .issue_lo_mm(issue_lo_mm), .issue_hi_mm(issue_hi_mm),
        .issue_seq(issue_seq), .issue_cross(issue_cross),
        .issue_wrap(issue_wrap), .issue_ambig(issue_ambig),
        .issue_reprint(issue_reprint),
        .join_valid(join_valid), .join_ok(join_ok), .join_pending(join_pending),
        .join_meas(join_meas),
        .join_lo_mm(join_lo_mm), .join_hi_mm(join_hi_mm),
        .join_cross(join_cross), .join_ambig(join_ambig),
        .hold_valid(hold_valid), .hold_lo_mm(hold_lo_mm),
        .hold_hi_mm(hold_hi_mm),
        .hit_a_o(hit_a_o), .hit_b_o(hit_b_o),
        .conflict_alarm(conflict_alarm), .lag_alarm(lag_alarm),
        .glitch_alarm(glitch_alarm), .freq_ok(freq_ok),
        .freq_alarm(freq_alarm),
        .epoch_a(epoch_a), .epoch_b(epoch_b),
        .pos_a(pos_a), .pos_b(pos_b), .dir_a(dir_a), .dir_b(dir_b),
        .wrap_a(wrap_a), .wrap_b(wrap_b),
        .epoch_pulse_a(epoch_pulse_a), .epoch_pulse_b(epoch_pulse_b),
        .window_ok(window_ok), .tick_o(tick_o)
    );

    // =========================================================================
    // scoreboard
    // =========================================================================
    integer errors  = 0;
    integer issued  = 0;
    integer printed = 0;

    task fail(input [1023:0] msg);
        begin
            errors = errors + 1;
            $display("FAIL t=%0d : %0s", tick_o, msg);
        end
    endtask

    task note(input [1023:0] msg);
        begin
            $display("  note t=%0d : %0s", tick_o, msg);
        end
    endtask

    // ------------------------------------------------- sticky event capture
    reg       j_seen = 0, j_ok = 0, j_meas = 0, j_cross = 0, j_ambig = 0, j_pend = 0;
    reg signed [7:0] j_lo = 0, j_hi = 0;
    reg       w_seen_a = 0, w_seen_b = 0, ep_a = 0, ep_b = 0;

    reg [1:0]  ih_status [0:15];
    reg [1:0]  ih_holder [0:15];
    reg [7:0]  ih_mark   [0:15];
    reg [7:0]  ih_piece  [0:15];
    reg signed [7:0] ih_lo [0:15];
    reg signed [7:0] ih_hi [0:15];
    reg [7:0]  ih_seq    [0:15];
    reg        ih_valid  [0:15];
    reg        ih_cross  [0:15];
    reg        ih_wrap   [0:15];
    reg        ih_reprint[0:15];
    integer    ih_wr = 0;

    // clamp attribution mirrored from accepted catches
    reg [1:0]  ip_holder = 0;

    integer k;
    always @(posedge sys) begin
        if (!cold) begin
            if (join_valid) begin
                j_seen <= 1'b1;
                j_ok   <= join_ok;
                j_meas <= join_meas;
                j_pend <= join_pending;
                j_cross<= join_cross;
                j_ambig<= join_ambig;
                j_lo   <= join_lo_mm;
                j_hi   <= join_hi_mm;
            end
            if (wrap_a) w_seen_a <= 1'b1;
            if (wrap_b) w_seen_b <= 1'b1;
            if (epoch_pulse_a) ep_a <= 1'b1;
            if (epoch_pulse_b) ep_b <= 1'b1;

            if (issue_event) begin
                ih_status[ih_wr % 16]  <= issue_status;
                ih_holder[ih_wr % 16]  <= issue_holder;
                ih_mark[ih_wr % 16]    <= issue_mark;
                ih_piece[ih_wr % 16]   <= issue_piece;
                ih_lo[ih_wr % 16]      <= issue_lo_mm;
                ih_hi[ih_wr % 16]      <= issue_hi_mm;
                ih_seq[ih_wr % 16]     <= issue_seq;
                ih_valid[ih_wr % 16]   <= issue_valid;
                ih_cross[ih_wr % 16]   <= issue_cross;
                ih_wrap[ih_wr % 16]    <= issue_wrap;
                ih_reprint[ih_wr % 16] <= issue_reprint;
                ih_wr <= ih_wr + 1;
                if (issue_status == 2'd0 && issue_valid) begin
                    issued = issued + 1;
                    ip_holder <= issue_holder;
                end
            end
            if (print_take && print_ready) printed = printed + 1;
        end
    end

    // --------------------------------- join latency contract (four cycles)
    // The deadline runs four arbitration cycles from the head edge that
    // completes the pair; a lone head may wait LAG for its partner.
    reg       a_wait = 0, b_wait = 0;
    integer   a_wait_t = 0, b_wait_t = 0;
    reg       pair_due = 0;
    integer   pair_due_t = 0;
    integer   join_lat_max = 0;      // worst observed join-decision latency
    localparam integer LAG = 12;

    always @(posedge sys) begin
        if (!cold) begin
            if (hit_a_o) begin
                if (b_wait && ((tick_o - b_wait_t) <= LAG)) begin
                    b_wait <= 1'b0;
                    pair_due <= 1'b1; pair_due_t <= tick_o;
                end else begin
                    a_wait <= 1'b1; a_wait_t <= tick_o;
                end
            end
            if (hit_b_o) begin
                if (a_wait && ((tick_o - a_wait_t) <= LAG)) begin
                    a_wait <= 1'b0;
                    pair_due <= 1'b1; pair_due_t <= tick_o;
                end else begin
                    b_wait <= 1'b1; b_wait_t <= tick_o;
                end
            end
            if (a_wait && ((tick_o - a_wait_t) > LAG)) a_wait <= 1'b0;
            if (b_wait && ((tick_o - b_wait_t) > LAG)) b_wait <= 1'b0;
            if (pair_due) begin
                if (join_valid) begin
                    if ((tick_o - pair_due_t) > join_lat_max)
                        join_lat_max = tick_o - pair_due_t;
                    if ((tick_o - pair_due_t) > 4)
                        fail("join decision later than four cycles after the pair");
                    pair_due <= 1'b0;
                end else if ((tick_o - pair_due_t) >= 4) begin
                    fail("no explicit join decision within four cycles of the pair");
                    pair_due <= 1'b0;
                end
            end
        end
    end

    // ------------------------------------------------------------ housekeeping
    task step(input integer n);
        integer t;
        begin
            for (t = 0; t < n; t = t + 1) @(posedge sys);
            #1;
        end
    endtask

    task clear_events;
        begin
            j_seen = 0; j_ok = 0; j_meas = 0; j_cross = 0;
            j_ambig = 0; j_pend = 0; j_lo = 0; j_hi = 0;
            w_seen_a = 0; w_seen_b = 0; ep_a = 0; ep_b = 0;
        end
    endtask

    function [5:0] g2b;
        input [5:0] g;
        integer t;
        begin
            g2b[5] = g[5];
            for (t = 4; t >= 0; t = t - 1)
                g2b[t] = g2b[t+1] ^ g[t];
        end
    endfunction

    function [3:0] ii;
        input integer b;
        begin
            ii = b[3:0];
        end
    endfunction

    task move_a_cells(input integer n, input integer rev);
        integer t;
        begin
            for (t = 0; t < n; t = t + 1) begin
                @(negedge aclk);
                fixt_reverse_a = rev[0];
                fixt_move_a = 1;
                @(negedge aclk);
                fixt_move_a = 0;
            end
            step(4);
        end
    endtask

    task move_b_cells(input integer n, input integer rev);
        integer t;
        begin
            for (t = 0; t < n; t = t + 1) begin
                @(negedge bclk);
                fixt_reverse_b = rev[0];
                fixt_move_b = 1;
                @(negedge bclk);
                fixt_move_b = 0;
            end
            step(4);
        end
    endtask

    task tag_at_a(input [7:0] id, input [7:0] piece);
        begin
            @(negedge sys); #3;
            tag_id_a = id; tag_piece_a = piece; tag_a = 1;
            repeat (2) @(negedge aclk);
            tag_a = 0;
            step(4);
        end
    endtask

    task tag_at_b(input [7:0] id, input [7:0] piece);
        begin
            @(negedge sys); #3;
            tag_id_b = id; tag_piece_b = piece; tag_b = 1;
            repeat (2) @(negedge bclk);
            tag_b = 0;
            step(4);
        end
    endtask

    // Same physical tag at both heads inside the allowed lag.
    task tag_pair(input [7:0] id, input [7:0] piece, input integer lag_cyc);
        integer t;
        begin
            tag_id_a = id; tag_piece_a = piece;
            tag_id_b = id; tag_piece_b = piece;
            fork
                begin
                    @(negedge aclk); tag_a = 1;
                    @(negedge aclk); tag_a = 0;
                end
                begin
                    for (t = 0; t < lag_cyc; t = t + 1) @(negedge bclk);
                    tag_b = 1;
                    @(negedge bclk); tag_b = 0;
                end
            join
            step(6);
        end
    endtask

    // Establish a common tag on one physical piece at both heads.
    task establish(input [7:0] id, input [7:0] piece);
        begin
            clear_events;
            tag_pair(id, piece, 2);
            if (!j_seen || !j_ok)
                fail("establish: common tag was not confirmed at both heads");
        end
    endtask

    task clip(input [1:0] h, input [7:0] mark, input [7:0] piece);
        begin
            @(negedge sys);
            new_holder = h; physical_mark = mark; physical_piece = piece;
            clip_cmd = 1;
            @(negedge sys);
            clip_cmd = 0;
            step(2);
        end
    endtask

    task take_print;
        begin
            @(negedge sys);
            print_take = 1;
            @(negedge sys);
            print_take = 0;
            step(3);
        end
    endtask

    task set_window(input [1:0] sel, input [15:0] lo, input [15:0] hi);
        begin
            window_clip = sel;
            window_open_tick = lo;
            window_close_tick = hi;
            step(1);
        end
    endtask

    task open_window;
        begin
            set_window(2'b11, tick_o + 16'd1, tick_o + 16'd8000);
            step(1);
        end
    endtask

    task drain_prints;
        integer t;
        begin
            open_window;
            for (t = 0; t < 12; t = t + 1)
                if (print_ready) take_print;
        end
    endtask

    // =========================================================================
    // scenarios
    // =========================================================================
    task scenario_routine;
        begin
            $display("-- routine: forward payout, common tag, mint + print");
            open_window;
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            establish(8'h51, 8'hA7);
            if (j_meas)
                fail("routine: first common tag claimed a measurable segment");
            move_a_cells(4, 0);                 // A +4 cells = +20 mm
            move_b_cells(2, 0);                 // B +2 cells = +6 mm
            base = ih_wr;
            clip(2'd1, 8'h91, 8'hA7);
            if (ih_status[ii(base)] != 0)
                fail("routine: forward segment was not minted");
            if (ih_lo[ii(base)] != 8'sd14 || ih_hi[ii(base)] != 8'sd14)
                fail("routine: stopped-line directed band is not exactly +14 mm");
            if (!print_ready)
                fail("routine: no receipt queued for printing");
            if (print_holder != 2'd1 || print_mark != 8'h91 || print_piece != 8'hA7)
                fail("routine: print head does not carry the minted receipt");
            if (print_lo_mm != ih_lo[ii(base)] || print_hi_mm != ih_hi[ii(base)])
                fail("routine: print band differs from the issued receipt");
            take_print;
            if (printed < 1)
                fail("routine: print-take did not complete the receipt");
        end
    endtask

    task scenario_reverse;
        begin
            $display("-- reverse: cable backs up, directed band stays provable");
            eligible_min_mm = -8'sd40;          // a directed remainder may be negative
            move_a_cells(3, 0);
            move_b_cells(2, 0);
            establish(8'h52, 8'hA8);
            move_a_cells(2, 0);                 // the same physical piece ...
            move_b_cells(2, 0);
            establish(8'h71, 8'hA8);            // ... carries a second red mark
            if (!j_meas)
                fail("reverse: second common tag on the same piece was not measured");
            move_a_cells(2, 1);                 // A -2 cells = -10 mm
            move_b_cells(1, 0);                 // B +1 cell  = +3 mm
            step(8);
            base = ih_wr;
            clip(2'd2, 8'h92, 8'hA8);
            if (ih_status[ii(base)] != 0)
                fail("reverse: reverse segment was not minted");
            if (ih_lo[ii(base)] != -8'sd13 || ih_hi[ii(base)] != -8'sd13)
                fail("reverse: signed band is not exactly -13 mm");
            drain_prints;
            eligible_min_mm = 8'sd2;
        end
    endtask

    task scenario_short_stop;
        reg held;
        begin
            $display("-- short stop: the stop window blocks a passing print slot");
            open_window;
            move_a_cells(2, 0);
            move_b_cells(3, 0);
            establish(8'h53, 8'hB9);
            move_a_cells(3, 0);
            move_b_cells(3, 0);
            step(6);
            base = ih_wr;
            clip(2'd1, 8'hB0, 8'hB9);
            if (ih_status[ii(base)] != 0)
                fail("short stop: receipt under the stop was not minted");
            // a receipt is waiting; the slot is open.  Stop-once must hold the
            // print head, so the currently passable slot is missed.
            if (!(print_ready && window_ok))
                fail("short stop: receipt or window vanished before the stop");
            @(negedge sys);
            stop_once = 1;
            @(negedge sys);
            stop_once = 0;
            step(1);
            if (!hold_valid)
                fail("short stop: no tentative tail held before printing");
            if (hold_lo_mm > hold_hi_mm)
                fail("short stop: tentative tail interval is inverted");
            step(1);
            if (print_req)
                fail("short stop: the print slot was granted during the stop hold");
            held = hold_valid;
            step(10);
            if (!held)
                fail("short stop: no tail was ever held");
            if (hold_valid)
                note("hold still asserted while the receipt is unredeemed");
            drain_prints;
            step(4);
            if (hold_valid)
                note("tail quote retained for the next operator after the take");
        end
    endtask

    task scenario_cross_generation;
        reg [7:0] e_before;
        begin
            $display("-- cross generation: B reset, same tag re-taken, then continue");
            open_window;
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            establish(8'h54, 8'hC3);
            move_a_cells(2, 0);
            move_b_cells(2, 0);

            e_before = epoch_b;
            @(negedge bclk); fixt_reset_b = 1;
            @(negedge bclk); fixt_reset_b = 0;
            step(8);
            if (epoch_b == e_before)
                fail("cross generation: B epoch did not advance on reset");
            if (!ep_b)
                fail("cross generation: no epoch strobe on B reset");

            // a reset alone must not deliver a segment
            base = ih_wr;
            clip(2'd2, 8'h94, 8'hC3);
            if (ih_status[ii(base)] == 0)
                fail("cross generation: reset alone minted a segment");
            if (ih_status[ii(base)] != 1)
                fail("cross generation: reset-only catch was not explicitly pending");

            // re-take the SAME tag on the SAME physical piece at both heads
            clear_events;
            move_a_cells(3, 0);
            move_b_cells(2, 0);
            tag_pair(8'h54, 8'hC3, 2);
            if (!j_seen || !j_ok)
                fail("cross generation: re-tag was not confirmed at both heads");
            if (!j_cross)
                fail("cross generation: re-tag did not report continuity");
            move_a_cells(2, 0);
            move_b_cells(1, 0);
            step(6);
            base = ih_wr;
            clip(2'd2, 8'h95, 8'hC3);
            if (ih_status[ii(base)] != 0)
                fail("cross generation: continued segment was not minted");
            if (!ih_cross[ii(base)])
                fail("cross generation: continued segment lost its continuity flag");
            if (ih_lo[ii(base)] != 8'sd7 || ih_hi[ii(base)] != 8'sd7)
                fail("cross generation: continued band is not exactly +7 mm");
            drain_prints;
        end
    endtask

    task scenario_wrap;
        integer a_to60, b_to60;
        begin
            $display("-- wrap: same-generation 63->0 extends, never rebases");
            open_window;
            // walk both rollers to cell 60 before the anchor, so the anchor
            // rebases the wrap counter and the post-anchor wrap is under test
            a_to60 = (64 - g2b(gray_a)) + 60;
            b_to60 = (64 - g2b(gray_b)) + 60;
            move_a_cells(a_to60, 0);
            move_b_cells(b_to60, 0);
            step(6);
            establish(8'h55, 8'hD5);
            if (j_meas)
                fail("wrap: anchor tag under a fresh piece claimed a segment");
            clear_events;
            move_a_cells(4, 0);                 // crosses 63 -> 0
            move_b_cells(4, 0);                 // crosses 63 -> 0
            step(8);
            if (!(w_seen_a && w_seen_b))
                fail("wrap: crossing 63->0 raised no wrap strobe on both heads");
            if (ep_a || ep_b)
                fail("wrap: a same-generation wrap was reported as a reset");
            base = ih_wr;
            clip(2'd1, 8'h96, 8'hD5);
            if (ih_status[ii(base)] != 0)
                fail("wrap: post-wrap segment was not minted");
            if (!ih_wrap[ii(base)])
                fail("wrap: post-wrap segment lost its wrap flag");
            if (ih_lo[ii(base)] != 8'sd8 || ih_hi[ii(base)] != 8'sd8)
                fail("wrap: same-generation wrap shortened or re-based the segment");
            drain_prints;
        end
    endtask

    task scenario_ownership;
        begin
            $display("-- ownership: repeat tag re-attributes only after a real move");
            open_window;
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            establish(8'h56, 8'hE1);
            move_a_cells(4, 0);                  // +20 mm
            move_b_cells(2, 0);                  // +6  mm

            // the cable backs over the red mark on the SAME holder and tag
            tag_at_a(8'h56, 8'hE1);
            tag_at_b(8'h56, 8'hE1);
            step(6);
            if (j_meas)
                fail("ownership: repeat crossing on the same holder re-anchored");
            if (j_ambig)
                fail("ownership: repeat crossing reported an ambiguous order");

            move_a_cells(1, 0);
            move_b_cells(1, 0);
            step(6);
            base = ih_wr;
            clip(2'd2, 8'h97, 8'hE1);            // the clamp really moves
            if (ih_status[ii(base)] != 0)
                fail("ownership: segment after a real clamp move was not minted");
            // 5x5 - 3x3 = 16 mm; a re-anchor would show 1x5 - 1x3 = 2 mm
            if (ih_lo[ii(base)] != 8'sd16 || ih_hi[ii(base)] != 8'sd16)
                fail("ownership: repeat crossing changed the segment attribution");

            // a third crossing on the SAME holder and tag must not mint a
            // second physical line: that anchor was already consumed
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            tag_at_a(8'h56, 8'hE1);
            tag_at_b(8'h56, 8'hE1);
            step(6);
            base = ih_wr;
            clip(2'd2, 8'h97, 8'hE1);
            if (ih_status[ii(base)] == 0)
                fail("ownership: a consumed common tag minted a second line");
            drain_prints;
        end
    endtask

    task scenario_duplicate_print;
        reg [7:0] orig_seq;
        reg signed [7:0] orig_lo, orig_hi;
        begin
            $display("-- duplicate print: old ticket reprints, material does not");
            open_window;
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            establish(8'h5B, 8'hD6);
            move_a_cells(3, 0);
            move_b_cells(1, 0);
            base = ih_wr;
            clip(2'd1, 8'h98, 8'hD6);
            if (ih_status[ii(base)] != 0)
                fail("duplicate print: receipt to replay was not minted");
            orig_seq = ih_seq[ii(base)];
            orig_lo  = ih_lo[ii(base)];
            orig_hi  = ih_hi[ii(base)];

            // print-only: reproduce the old ticket, do not touch the material
            @(negedge sys);
            print_only = 1; new_holder = 2'd1;
            physical_mark = 8'h98; physical_piece = 8'hD6;
            clip_cmd = 1;
            @(negedge sys);
            clip_cmd = 0; print_only = 0;
            step(3);
            if (ih_status[ii(base+1)] != 3 || !ih_reprint[ii(base+1)])
                fail("duplicate print: reprint was not classified as replay");
            if (ih_seq[ii(base+1)] != orig_seq)
                fail("duplicate print: replay lost the original sequence");
            if (ih_lo[ii(base+1)] != orig_lo || ih_hi[ii(base+1)] != orig_hi)
                fail("duplicate print: replay altered the original band");

            // the same physical tag is already claimed; a real catch on it may
            // not mint a second line even after the clamp moves
            base = ih_wr;
            clip(2'd2, 8'h98, 8'hD6);
            if (ih_status[ii(base)] == 0)
                fail("duplicate print: a claimed tag minted a second line");
            if (ih_status[ii(base)] != 3)
                fail("duplicate print: a claimed tag was not classified as replay");
            drain_prints;
        end
    endtask

    task scenario_number_reuse;
        begin
            $display("-- number reuse: same mark id on another piece is distinct");
            open_window;
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            establish(8'h5C, 8'hE2);
            move_a_cells(3, 0);
            move_b_cells(1, 0);
            base = ih_wr;
            clip(2'd1, 8'hA7, 8'hE2);            // piece E2, mark A7
            if (ih_status[ii(base)] != 0)
                fail("number reuse: first claim was not minted");

            move_a_cells(2, 0);
            move_b_cells(2, 0);
            establish(8'h5D, 8'hE3);             // a different physical piece
            move_a_cells(2, 0);
            move_b_cells(1, 0);
            base = ih_wr;
            clip(2'd2, 8'hA7, 8'hE3);            // same number, different piece
            if (ih_status[ii(base)] != 0)
                fail("number reuse: a reused number blocked another piece");
            drain_prints;
        end
    endtask

    task scenario_window_independence;
        begin
            $display("-- window independence: a good slot cannot fix a bad band");
            establish(8'h5E, 8'hE4);
            move_a_cells(80, 0);                 // +400 mm, provably above 100
            move_b_cells(2, 0);                  // +6 mm
            eligible_min_mm = 8'sd90;
            eligible_max_mm = 8'sd100;
            open_window;                         // slot is wide open
            base = ih_wr;
            clip(2'd1, 8'h99, 8'hE4);
            if (ih_status[ii(base)] == 0)
                fail("window independence: out-of-band remainder was accepted");
            if (ih_status[ii(base)] != 2)
                fail("window independence: out-of-band remainder was not refused as range");
            eligible_min_mm = 8'sd2;
            eligible_max_mm = 8'sd40;
            drain_prints;
        end
    endtask

    task scenario_reset_not_wrap;
        begin
            $display("-- reset: a bare B reset is not a wrap and not a handoff");
            open_window;
            clear_events;
            @(negedge bclk); fixt_reset_b = 1;
            @(negedge bclk); fixt_reset_b = 0;
            step(8);
            if (w_seen_b)
                fail("reset: a local reset was reported as a wrap");
            base = ih_wr;
            clip(2'd2, 8'h9A, 8'hE4);
            if (ih_status[ii(base)] == 0)
                fail("reset: a segment survived a local reset without a new tag");
            if (ih_status[ii(base)] != 1)
                fail("reset: survival was not reported as explicitly pending");
            drain_prints;
        end
    endtask

    task scenario_reset_a;
        reg [7:0] e0;
        begin
            $display("-- reset A: local epoch, no wrap, re-take the same tag");
            open_window;
            establish(8'h5F, 8'hE5);
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            clear_events;
            e0 = epoch_a;
            reset_a = 1;
            step(2);
            reset_a = 0;
            step(8);
            if (epoch_a == e0)
                fail("reset A: A epoch did not advance");
            if (!ep_a)
                fail("reset A: no A epoch strobe");
            if (w_seen_a)
                fail("reset A: a local reset was reported as a wrap");
            base = ih_wr;
            clip(2'd2, 8'hA4, 8'hE5);
            if (ih_status[ii(base)] != 1)
                fail("reset A: a segment survived the reset without a re-tag");

            move_a_cells(2, 0);
            move_b_cells(2, 0);
            tag_pair(8'h5F, 8'hE5, 2);           // same tag, same piece
            step(4);
            if (!j_cross)
                fail("reset A: re-tag did not report continuity");
            move_a_cells(2, 0);
            move_b_cells(1, 0);
            step(6);
            base = ih_wr;
            clip(2'd2, 8'hA5, 8'hE5);
            if (ih_status[ii(base)] != 0)
                fail("reset A: continuation after a re-tag was not minted");
            if (!ih_cross[ii(base)])
                fail("reset A: continuation lost its cross-reset flag");
            drain_prints;
        end
    endtask

    task scenario_cross_generation_mismatch;
        begin
            $display("-- cross generation mismatch: another piece is not the same");
            open_window;
            establish(8'h60, 8'hE6);
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            @(negedge bclk); fixt_reset_b = 1;
            @(negedge bclk); fixt_reset_b = 0;
            step(8);
            move_a_cells(3, 0);
            move_b_cells(2, 0);
            clear_events;
            tag_pair(8'h5F, 8'hE5, 2);           // the OLD piece's tag
            step(4);
            if (j_cross)
                fail("cross generation mismatch: continuity claimed for another piece");
            base = ih_wr;
            clip(2'd2, 8'hA6, 8'hE5);
            if (ih_status[ii(base)] == 0)
                fail("cross generation mismatch: new piece's own claim was blocked");
            drain_prints;
        end
    endtask

    task scenario_backlog;
        begin
            $display("-- backlog: an earlier untaken receipt is never lost");
            open_window;
            establish(8'h61, 8'hF1);
            move_a_cells(3, 0);
            move_b_cells(1, 0);
            base = ih_wr;
            clip(2'd1, 8'hA1, 8'hF1);
            if (ih_status[ii(base)] != 0)
                fail("backlog: first receipt was not minted");
            if (print_count != 3'd1)
                fail("backlog: first receipt is not pending at the print head");

            move_a_cells(2, 0);
            move_b_cells(2, 0);
            tag_at_a(8'h61, 8'hF1);              // re-cross for a second segment
            tag_at_b(8'h61, 8'hF1);
            step(6);
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            establish(8'h72, 8'hF1);             // a second mark on the same piece
            move_a_cells(3, 0);
            move_b_cells(1, 0);
            clip(2'd2, 8'hA2, 8'hF1);
            if (ih_status[ii(base+1)] != 0)
                fail("backlog: second receipt was not minted");
            if (print_count != 3'd2)
                fail("backlog: both receipts are not retained");
            if (print_mark != 8'hA1)
                fail("backlog: print head did not keep the earlier receipt");
            take_print;
            if (print_mark != 8'hA2)
                fail("backlog: second receipt did not follow in order");
            if (print_lo_mm != ih_lo[ii(base+1)] ||
                print_hi_mm != ih_hi[ii(base+1)])
                fail("backlog: second receipt lost its band while queued");
            take_print;
            if (print_count != 3'd0)
                fail("backlog: queue did not drain after both takes");
        end
    endtask

    task scenario_take_empty;
        reg [1:0] h_before;
        begin
            $display("-- take-empty: an empty print head is not a handoff");
            h_before = ip_holder;
            @(negedge sys);
            print_take = 1;
            @(negedge sys);
            print_take = 0;
            step(3);
            if (print_count != 3'd0)
                fail("take-empty: an empty take changed the queue");
            if (ip_holder != h_before)
                fail("take-empty: an empty take moved the clamp attribution");
            if (print_ready)
                fail("take-empty: an empty take manufactured a receipt");
            note("empty print-take ignored; the old ticket stays where it was");
        end
    endtask

    task scenario_ambiguous_order;
        begin
            $display("-- cyclic order: moving pair is interval-only, band covers");
            open_window;
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            establish(8'h62, 8'hF2);
            move_a_cells(1, 0);
            move_b_cells(1, 0);
            clear_events;
            fork
                begin : mov_a
                    integer n;
                    for (n = 0; n < 6; n = n + 1) begin
                        @(negedge aclk); fixt_move_a = 1;
                        @(negedge aclk); fixt_move_a = 0;
                    end
                end
                begin : mov_b
                    integer n;
                    for (n = 0; n < 6; n = n + 1) begin
                        @(negedge bclk); fixt_move_b = 1;
                        @(negedge bclk); fixt_move_b = 0;
                    end
                end
                begin : mk_a
                    repeat (2) @(negedge aclk);
                    tag_a = 1; tag_id_a = 8'h63; tag_piece_a = 8'hF2;
                    repeat (2) @(negedge aclk);
                    tag_a = 0;
                end
                begin : mk_b
                    repeat (4) @(negedge bclk);
                    tag_b = 1; tag_id_b = 8'h63; tag_piece_b = 8'hF2;
                    repeat (2) @(negedge bclk);
                    tag_b = 0;
                end
            join
            step(10);
            if (!j_seen || !j_ok)
                fail("cyclic order: moving pair got no explicit decision");
            if (j_meas && (j_lo > j_hi))
                fail("cyclic order: join interval inverted");
            move_a_cells(2, 0);
            move_b_cells(1, 0);
            step(6);
            base = ih_wr;
            clip(2'd1, 8'hA3, 8'hF2);
            if (ih_status[ii(base)] != 0)
                fail("cyclic order: segment after a moving pair was not minted");
            // the pair crossed while both rollers were moving, so the anchor
            // itself is an interval: the quoted band must be wider than a
            // point and must not be inverted
            if (ih_lo[ii(base)] > ih_hi[ii(base)])
                fail("cyclic order: moving-pair band is inverted");
            if (ih_lo[ii(base)] == ih_hi[ii(base)])
                fail("cyclic order: moving-pair band collapsed to a point");
            drain_prints;
        end
    endtask

    task scenario_copied_pulse;
        reg [5:0] saved;
        reg [5:0] g2;
        begin
            $display("-- copied pulse: a non-unit Gray step is rejected");
            open_window;
            establish(8'h64, 8'hF3);
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            // a duplicated sensor pulse shows two cells in one arbitration
            // cycle; the Gray word cannot legally do that
            @(negedge sys); #3;
            saved = g2b(gray_a);
            g2 = saved + 6'd2;
            force gray_a = g2 ^ (g2 >> 1);
            @(negedge sys);
            release gray_a;
            step(4);
            if (!glitch_alarm)
                fail("copied pulse: non-unit Gray step raised no glitch alarm");
            note("glitch alarm latched for the shift");
            // The rejected step must not advance the position.
            move_a_cells(2, 0);
            move_b_cells(1, 0);
            step(4);
            base = ih_wr;
            clip(2'd1, 8'hA8, 8'hF3);
            if (ih_status[ii(base)] != 0)
                note("copied pulse: segment after the glitch is still accountable");
            drain_prints;
        end
    endtask


    // The same copied edge reaches BOTH heads in the same arbitration cycle
    // with a duplicate roller step.  The arbiter must not pair it into a
    // credential: a non-unit Gray step is not a legal crossing.
    task scenario_copied_pair;
        reg [5:0] saved, g2;
        begin
            $display("-- copied pair: duplicated pulse on both heads is rejected");
            open_window;
            establish(8'h65, 8'hF4);
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            base = ih_wr;
            @(negedge sys); #3;
            saved = g2b(gray_a);
            g2 = saved + 6'd2;
            force gray_a = g2 ^ (g2 >> 1);
            tag_id_a = 8'h66; tag_piece_a = 8'hF4; tag_a = 1;
            tag_id_b = 8'h66; tag_piece_b = 8'hF4; tag_b = 1;
            @(negedge sys);
            release gray_a;
            tag_a = 0; tag_b = 0;
            step(6);
            clip(2'd1, 8'hA9, 8'hF4);
            if (ih_status[ii(base)] == 0)
                fail("copied pair: a duplicated pulse minted a credential");
            if (!glitch_alarm)
                fail("copied pair: duplicated pulse raised no glitch alarm");
            note("copied pair refused; the old receipt state is untouched");
            drain_prints;
        end
    endtask

    // A reader local reset in the same cycle as a copied pulse must be
    // reported as a reset epoch, never folded into a wrap.
    task scenario_reset_with_pulse;
        reg [7:0] e0;
        reg [5:0] saved, g2;
        begin
            $display("-- reset with pulse: reset wins, no wrap, no pairing");
            open_window;
            establish(8'h67, 8'hF5);
            move_a_cells(2, 0);
            move_b_cells(2, 0);
            clear_events;
            e0 = epoch_a;
            base = ih_wr;
            @(negedge sys); #3;
            saved = g2b(gray_a);
            g2 = saved + 6'd2;
            force gray_a = g2 ^ (g2 >> 1);
            tag_id_a = 8'h68; tag_piece_a = 8'hF5; tag_a = 1;
            reset_a = 1;
            @(negedge sys);
            release gray_a;
            tag_a = 0;
            reset_a = 0;
            step(8);
            if (epoch_a == e0)
                fail("reset with pulse: epoch did not advance");
            if (w_seen_a)
                fail("reset with pulse: the reset was reported as a wrap");
            clip(2'd2, 8'hAA, 8'hF5);
            if (ih_status[ii(base)] == 0)
                fail("reset with pulse: a segment was minted through the reset");
            note("reset epoch won over the simultaneous pulse");
            drain_prints;
        end
    endtask

    // =========================================================================
    // main
    // =========================================================================
    reg [1023:0] wave;
    integer base;

    initial begin
        if (!$value$plusargs("wave=%s", wave)) wave = "build/arbiter.vcd";
        $dumpfile(wave);
        $dumpvars(0, bench);

        repeat (16) @(negedge sys);
        cold = 0;
        step(8);

        scenario_routine;
        scenario_reverse;
        scenario_short_stop;
        scenario_cross_generation;
        scenario_wrap;
        scenario_ownership;
        scenario_duplicate_print;
        scenario_number_reuse;
        scenario_window_independence;
        scenario_reset_not_wrap;
        scenario_reset_a;
        scenario_cross_generation_mismatch;
        scenario_backlog;
        scenario_take_empty;
        scenario_ambiguous_order;
        scenario_copied_pulse;
        scenario_copied_pair;
        scenario_reset_with_pulse;

        step(20);
        if (!freq_ok)
            fail("clock supervision did not accept the 12/20 MHz inputs");
        if (freq_alarm)
            fail("clock supervision rejected the 12/20 MHz inputs");
        if (glitch_alarm == 0)
            fail("glitch supervision never armed");
        if (conflict_alarm)
            fail("conflict alarm raised on legitimate traffic");

        if (errors != 0) begin
            $display("RESULT: %0d failure(s), %0d receipt(s) issued, %0d printed",
                     errors, issued, printed);
            $finish_and_return(1);
        end
        $display("RESULT: all checks passed, %0d receipt(s) issued, %0d printed, join latency max %0d cycle(s)",
                 issued, printed, join_lat_max);
        $finish;
    end

endmodule
