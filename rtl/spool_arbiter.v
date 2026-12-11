`timescale 1ns/1ps
// =============================================================================
// spool_arbiter
// -----------------------------------------------------------------------------
// Segment arbiter for the two-spool payout / clip bench.
//
// Reader A is the 12 MHz payout head, reader B the 20 MHz take-up head.  The
// heads sit a fixed distance apart and their local counters never clear in the
// same cycle.  A receipt for a physically delivered segment is minted only
// after a *common tag* (identical mark id AND identical physical piece) has
// been observed by BOTH heads, which yields one anchor per head inside that
// head's own epoch.  Delivered length is the directed displacement of each
// head about its own anchor:
//
//     len = (pos_a - anchor_a) * MM_A  -  (pos_b - anchor_b) * MM_B
//
// The two most recent counters are never subtracted at an arbitrary instant.
//
// Per reader:
//   * a same-generation wrap (63->0 forward, 0->63 reverse) extends the signed
//     position and raises wrap_*; it does NOT disturb the anchor;
//   * a local reset raises the epoch, invalidates that reader's anchor and
//     raises epoch_pulse_*; it is reported separately from a wrap.
// After a reset the same physical piece must be re-tagged at both heads before
// any further length is claimed.  Only then is cross-generation continuity
// asserted.  Only B exposes a generation counter; A's epoch moves on cold or
// on the optional reset_a input.
//
// Timing discipline:
//   * every reader-domain signal enters the arbitration domain through a
//     two-flop synchroniser and is qualified by an epoch check;
//   * an edge is up to three arbitration cycles old when it is observed, so
//     each reader keeps a short position history.  The anchor is stored as a
//     provable interval [lo,hi] covering exactly that history plus the step
//     that is pending in the same cycle.  When the line is stopped at the
//     crossing the interval folds to a single cell and the provable band is
//     tight; when the line is moving the band widens, which is exactly the
//     case where the relative order is only known as an interval.
//   * the join decision is registered and appears no later than the cycle
//     after the second head's edge is visible in this domain: either join_ok
//     or join_pending, never more than four cycles after that edge is seen.
//
// Print-slot discipline:
//   * the payout window only produces print_req; it never contributes to
//     length validity, so a good slot cannot turn a bad remainder into a good
//     one.
//   * an accepted receipt is registered and is never recomputed, so
//     cross-domain confirmation cannot change an already offered segment.
//   * eligibility is judged on the whole provable band: if the band is not
//     entirely inside the field-eligible limits the segment is either out of
//     range (fully outside) or still unprovable (straddling), and the old
//     ticket is retained.
//   * only one unredeemed catch may wait for an unaccepted print credential,
//     matching the physical tooling.
// =============================================================================
module spool_arbiter #(
    parameter integer MM_A       = 5,   // mm per directed reader-A cell
    parameter integer MM_B       = 3,   // mm per directed reader-B cell
    parameter integer LAG_CYCLES = 12,  // max arbitration cycles between hits
    parameter integer QDEPTH     = 4,   // print-receipt queue depth
    parameter integer UTAB       = 8,   // accepted-claim table depth
    parameter integer FMIN_A     = 12,  // A edges per 64 sys cycles
    parameter integer FMAX_A     = 20,
    parameter integer FMIN_B     = 22,  // B edges per 64 sys cycles
    parameter integer FMAX_B     = 30
)(
    input  wire               system_clk,
    input  wire               cold,

    // ---- reader local domains -------------------------------------------
    input  wire               clk_a,
    input  wire               clk_b,
    input  wire [5:0]         gray_a,
    input  wire [5:0]         gray_b,
    input  wire               reset_a,
    input  wire               reset_b,
    input  wire [2:0]         generation_b,

    // ---- per-reader physical tag sensor ---------------------------------
    input  wire               mark_hit_a,
    input  wire               mark_hit_b,
    input  wire [7:0]         mark_id_a,
    input  wire [7:0]         mark_id_b,
    input  wire [7:0]         mark_piece_a,
    input  wire [7:0]         mark_piece_b,

    // ---- clip catch / print interface -----------------------------------
    input  wire               clip_cmd,
    input  wire               print_take,
    input  wire               print_only,
    input  wire [1:0]         new_holder,
    input  wire [7:0]         physical_mark,
    input  wire [7:0]         physical_piece,

    // ---- payout / print slot --------------------------------------------
    input  wire [1:0]         window_clip,       // {B-ok, A-ok}
    input  wire [15:0]        window_open_tick,
    input  wire [15:0]        window_close_tick,
    input  wire signed [7:0]  eligible_min_mm,
    input  wire signed [7:0]  eligible_max_mm,
    input  wire signed [7:0]  adj_lo,
    input  wire signed [7:0]  adj_hi,
    input  wire               stop_once,

    // ---- print head ------------------------------------------------------
    output wire               print_req,
    output wire               print_stalled,
    output wire               print_ready,
    output wire [1:0]         print_holder,
    output wire [7:0]         print_mark,
    output wire [7:0]         print_piece,
    output wire signed [7:0]  print_lo_mm,
    output wire signed [7:0]  print_hi_mm,
    output wire [7:0]         print_seq,
    output wire [3:0]         print_flags,
    output wire [2:0]         print_count,
    output reg                print_window_miss,

    // ---- issued receipt --------------------------------------------------
    output reg                issue_event,
    output reg                issue_valid,
    output reg  [1:0]         issue_status,
    output reg  [1:0]         issue_holder,
    output reg  [7:0]         issue_mark,
    output reg  [7:0]         issue_piece,
    output reg  signed [7:0]  issue_lo_mm,
    output reg  signed [7:0]  issue_hi_mm,
    output reg  [7:0]         issue_seq,
    output reg                issue_cross,
    output reg                issue_wrap,
    output reg                issue_ambig,
    output reg                issue_reprint,

    // ---- common-tag join decision (four-cycle guarantee) -----------------
    output reg                join_valid,
    output reg                join_ok,
    output reg                join_pending,
    output reg                join_meas,
    output reg  signed [7:0]  join_lo_mm,
    output reg  signed [7:0]  join_hi_mm,
    output reg                join_cross,
    output reg                join_ambig,

    // ---- tentative tail held before printing -----------------------------
    output wire               hold_valid,
    output wire signed [7:0]  hold_lo_mm,
    output wire signed [7:0]  hold_hi_mm,

    // ---- arbitration-domain edge view (supervision / bench) --------------
    output wire               hit_a_o,
    output wire               hit_b_o,

    // ---- evidence / supervision -----------------------------------------
    output reg                conflict_alarm,
    output reg                lag_alarm,
    output reg                glitch_alarm,
    output reg                freq_ok,
    output reg                freq_alarm,
    output reg  [7:0]         epoch_a,
    output reg  [7:0]         epoch_b,
    output reg  signed [15:0] pos_a,
    output reg  signed [15:0] pos_b,
    output reg                dir_a,
    output reg                dir_b,
    output reg                wrap_a,
    output reg                wrap_b,
    output reg                epoch_pulse_a,
    output reg                epoch_pulse_b,
    output wire               window_ok,
    output wire [15:0]        tick_o
);

    // ---------------------------------------------------------------- status
    localparam [1:0] ST_OK      = 2'd0,   // new unique receipt minted
                     ST_PENDING = 2'd1,   // explicitly not provable yet
                     ST_RANGE   = 2'd2,   // outside the field-eligible band
                     ST_REPLAY  = 2'd3;   // already claimed / reprint only

    // =========================================================================
    // synchronisers
    // =========================================================================
    reg [5:0] ga_s1, ga_s2, gb_s1, gb_s2;
    reg       ra_s1, ra_s2, ra_s3;
    reg       rb_s1, rb_s2, rb_s3;
    reg [2:0] gn_s1, gn_s2, last_gen;
    reg       ha_s1, ha_s2, ha_s3;
    reg       hb_s1, hb_s2, hb_s3;
    reg       ca_s1, ca_s2, ca_s3;
    reg       cb_s1, cb_s2, cb_s3;
    reg [7:0] ida_1, ida_2, idb_1, idb_2;
    reg [7:0] pca_1, pca_2, pcb_1, pcb_2;

    wire a_hit = ha_s2 & ~ha_s3;
    wire b_hit = hb_s2 & ~hb_s3;
    assign hit_a_o = a_hit;
    assign hit_b_o = b_hit;

    function [5:0] gray2bin;
        input [5:0] g;
        integer k;
        begin
            gray2bin[5] = g[5];
            for (k = 4; k >= 0; k = k - 1)
                gray2bin[k] = gray2bin[k+1] ^ g[k];
        end
    endfunction

    function signed [15:0] min2s;
        input signed [15:0] x0, x1;
        begin
            min2s = (x1 < x0) ? x1 : x0;
        end
    endfunction
    function signed [15:0] max2s;
        input signed [15:0] x0, x1;
        begin
            max2s = (x1 > x0) ? x1 : x0;
        end
    endfunction
    function signed [7:0] clamp8s;
        input signed [23:0] v;
        begin
            if (v < -24'sd128)     clamp8s = -8'sd128;
            else if (v > 24'sd127) clamp8s = 8'sd127;
            else                   clamp8s = v[7:0];
        end
    endfunction

    // =========================================================================
    // registered state
    // =========================================================================
    reg        a_ready, b_ready;
    reg [1:0]  a_settle, b_settle;
    reg [5:0]  last_a, last_b;
    reg signed [15:0] pos_a_h1;
    reg signed [15:0] pos_b_h1;

    wire [5:0] bin_a = gray2bin(ga_s2);
    wire [5:0] bin_b = gray2bin(gb_s2);

    // directed step pending in this cycle and the position after it
    reg signed [15:0] pos_a_next, pos_b_next;
    always @(*) begin
        if (!a_ready)
            pos_a_next = pos_a;
        else if (bin_a == last_a + 6'd1)
            pos_a_next = pos_a + 16'sd1;
        else if (bin_a == last_a - 6'd1)
            pos_a_next = pos_a - 16'sd1;
        else
            pos_a_next = pos_a;
    end
    always @(*) begin
        if (!b_ready)
            pos_b_next = pos_b;
        else if (bin_b == last_b + 6'd1)
            pos_b_next = pos_b + 16'sd1;
        else if (bin_b == last_b - 6'd1)
            pos_b_next = pos_b - 16'sd1;
        else
            pos_b_next = pos_b;
    end

    // interval of positions the crossing may have happened at, this cycle
    wire signed [15:0] pa_lo_c = min2s(min2s(pos_a_next, pos_a), pos_a_h1);
    wire signed [15:0] pa_hi_c = max2s(max2s(pos_a_next, pos_a), pos_a_h1);
    wire signed [15:0] pb_lo_c = min2s(min2s(pos_b_next, pos_b), pos_b_h1);
    wire signed [15:0] pb_hi_c = max2s(max2s(pos_b_next, pos_b), pos_b_h1);

    // anchors, each valid only inside its reader's epoch
    reg               anch_a_v, anch_b_v;
    reg signed [15:0] anch_a_p, anch_b_p;
    reg signed [15:0] anch_a_lo, anch_a_hi;
    reg signed [15:0] anch_b_lo, anch_b_hi;
    reg [7:0]         anch_a_e, anch_b_e;
    reg               anch_valid;
    reg [7:0]         anch_mark, anch_piece;
    reg [1:0]         anch_hold;
    reg               anch_cyc_amb;
    reg               anch_used;

    reg               resume_pending;
    reg               cross_gen_ok;
    reg               pre_tag_valid;
    reg [7:0]         pre_tag_id, pre_tag_piece;
    reg               cm_valid;              // last confirmed common tag
    reg [7:0]         cm_id, cm_piece;

    reg [7:0]         seg_wrap;
    reg [1:0]         actual_holder;

    // lone tag observations
    reg               pa_v, pb_v;
    reg [7:0]         pa_id, pa_piece, pb_id, pb_piece;
    reg signed [15:0] pa_p, pa_lo, pa_hi;
    reg signed [15:0] pb_p, pb_lo, pb_hi;
    reg [7:0]         pa_e, pb_e;
    reg [15:0]        pa_t, pb_t;

    // print-receipt queue
    reg [7:0]  q_mark  [0:QDEPTH-1];
    reg [7:0]  q_piece [0:QDEPTH-1];
    reg [1:0]  q_hold  [0:QDEPTH-1];
    reg signed [7:0] q_lo [0:QDEPTH-1];
    reg signed [7:0] q_hi [0:QDEPTH-1];
    reg [7:0]  q_seq   [0:QDEPTH-1];
    reg [3:0]  q_flags [0:QDEPTH-1];
    reg [QDEPTH-1:0] q_valid;
    reg [1:0]  q_head, q_tail;
    reg [2:0]  q_count;

    // accepted-claim table: survives reader resets, cleared only by cold
    reg [7:0]  u_mark  [0:UTAB-1];
    reg [7:0]  u_piece [0:UTAB-1];
    reg [1:0]  u_hold  [0:UTAB-1];
    reg signed [7:0] u_lo [0:UTAB-1];
    reg signed [7:0] u_hi [0:UTAB-1];
    reg [7:0]  u_seq   [0:UTAB-1];
    reg [UTAB-1:0] u_valid;

    // one proven segment may wait for the print queue to drain
    reg        rt_valid, rt_reprint;
    reg [7:0]  rt_mark, rt_piece, rt_seq;
    reg signed [7:0] rt_lo, rt_hi;
    reg [1:0]  rt_holder;
    reg [3:0]  rt_flags;

    // tentative tail promised to the next operator
    reg        tail_valid;
    reg signed [7:0] tail_lo, tail_hi;

    reg [7:0]  seq_cur;
    reg [15:0] tick;
    reg        win_prev;
    reg        stop_hold;
    reg [2:0]  stop_cnt;

    reg [7:0]  fcnt, eca, ecb;
    reg        freq_done;

    integer i;

    assign tick_o = tick;

    // =========================================================================
    // tag pairing evaluation
    // =========================================================================
    wire same_cycle    = a_hit & b_hit;
    wire same_match    = same_cycle & (ida_2 == idb_2) & (pca_2 == pcb_2);
    wire same_conflict = same_cycle & ~same_match;
    wire a_seen_first  = b_hit & ~a_hit & pa_v & (idb_2 == pa_id) &
                         (pcb_2 == pa_piece) && ((tick - pa_t) <= LAG_CYCLES);
    wire b_seen_first  = a_hit & ~b_hit & pb_v & (ida_2 == pb_id) &
                         (pca_2 == pb_piece) && ((tick - pb_t) <= LAG_CYCLES);
    wire tag_ev        = same_match | a_seen_first | b_seen_first;

    reg [7:0]  tg_id, tg_piece;
    reg signed [15:0] tg_pa, tg_pb, tg_pa_lo, tg_pa_hi, tg_pb_lo, tg_pb_hi;
    reg [7:0]  tg_ea, tg_eb;
    reg        tg_amb;
    reg        tg_cross_match;
    reg        reanchor;
    reg        tag_pair_ok;
    reg        join_meas_c;
    reg signed [23:0] join_lo, join_hi;

    always @(*) begin
        tg_id = ida_2; tg_piece = pca_2;
        tg_pa = pos_a; tg_pb = pos_b;
        tg_pa_lo = pa_lo_c; tg_pa_hi = pa_hi_c;
        tg_pb_lo = pb_lo_c; tg_pb_hi = pb_hi_c;
        tg_ea = epoch_a; tg_eb = epoch_b;
        tg_amb = 1'b0;

        if (same_match) begin
            // both heads in the same arbitration cycle: the relative order is
            // only known as an interval
            tg_amb = 1'b1;
        end else if (a_seen_first) begin
            tg_id = idb_2; tg_piece = pcb_2;
            tg_pa = pa_p; tg_pa_lo = pa_lo; tg_pa_hi = pa_hi;
            tg_pb = pos_b; tg_pb_lo = pb_lo_c; tg_pb_hi = pb_hi_c;
            tg_ea = pa_e; tg_eb = epoch_b;
        end else if (b_seen_first) begin
            tg_id = ida_2; tg_piece = pca_2;
            tg_pa = pos_a; tg_pa_lo = pa_lo_c; tg_pa_hi = pa_hi_c;
            tg_pb = pb_p; tg_pb_lo = pb_lo; tg_pb_hi = pb_hi;
            tg_ea = epoch_a; tg_eb = pb_e;
        end

        tg_cross_match = pre_tag_valid && (tg_id == pre_tag_id) &&
                         (tg_piece == pre_tag_piece);

        // A repeated crossing of the same common tag on the same holder is the
        // cable backing over a red mark.  It must not re-anchor; ownership may
        // only move once the clamp physically changes position.
        reanchor = ~anch_valid ||
                   (tg_id != anch_mark) || (tg_piece != anch_piece) ||
                   (actual_holder != anch_hold);

        // A pair is confirmed whenever both matching heads are inside the lag
        // window, both readers are initialised and no epoch moved under them.
        tag_pair_ok = tag_ev && a_ready && b_ready && ~lag_alarm &&
                      (tg_ea == epoch_a) && (tg_eb == epoch_b);

        // A measurable continuation additionally needs an earlier anchor of the
        // same physical piece.
        join_meas_c = tag_pair_ok && reanchor && anch_valid &&
                      (anch_piece == tg_piece) &&
                      (anch_a_e == epoch_a) && (anch_b_e == epoch_b);

        join_lo = (tg_pa_lo - anch_a_hi) * MM_A -
                  (tg_pb_hi - anch_b_lo) * MM_B + adj_lo;
        join_hi = (tg_pa_hi - anch_a_lo) * MM_A -
                  (tg_pb_lo - anch_b_hi) * MM_B + adj_hi;
        if (!join_meas_c) begin
            join_lo = 24'sd0;
            join_hi = 24'sd0;
        end
    end

    // ---- clip-time segment evaluation ---------------------------------------
    // ev_geom: both readers and an anchor exist, so a directed interval can be
    //          computed and may be quoted to the next operator.
    // ev_meas: the segment is additionally attributable to this physical piece
    //          and may become a receipt.
    reg        ev_geom, ev_meas, ev_dup, ev_have_slot;
    reg signed [23:0] ev_lo, ev_hi;
    reg signed [7:0]  ev_lo8, ev_hi8;
    reg [1:0]  ev_slot;
    reg [1:0]  ev_status;
    reg        ev_wrapf;

    always @(*) begin
        ev_geom = a_ready && b_ready && anch_a_v && anch_b_v && anch_valid &&
                  ~resume_pending &&
                  (anch_a_e == epoch_a) && (anch_b_e == epoch_b);
        // A receipt may be minted against an anchor at most once.  A genuine
        // re-tag creates a new anchor and clears the flag; a repeat crossing of
        // the same tag on the same holder does not, so it can never mint a
        // second physical line.
        ev_meas = ev_geom && ~lag_alarm && (physical_piece == anch_piece) &&
                  ~anch_used;

        ev_lo  = (pos_a - anch_a_hi) * MM_A - (pos_b - anch_b_lo) * MM_B
                 + adj_lo;
        ev_hi  = (pos_a - anch_a_lo) * MM_A - (pos_b - anch_b_hi) * MM_B
                 + adj_hi;
        ev_lo8 = clamp8s(ev_lo);
        ev_hi8 = clamp8s(ev_hi);
        ev_wrapf = (seg_wrap != 8'd0);

        ev_dup = 1'b0;
        ev_have_slot = 1'b0;
        ev_slot = 2'd0;
        for (i = 0; i < UTAB; i = i + 1) begin
            if (u_valid[i] && (u_mark[i] == physical_mark) &&
                (u_piece[i] == physical_piece))
                ev_dup = 1'b1;
            if (!u_valid[i] && !ev_have_slot) begin
                ev_have_slot = 1'b1;
                ev_slot = i[1:0];
            end
        end

        if (ev_dup)
            ev_status = ST_REPLAY;
        else if (!ev_geom)
            ev_status = ST_PENDING;
        else if (ev_hi8 < eligible_min_mm || ev_lo8 > eligible_max_mm)
            ev_status = ST_RANGE;      // provably outside the band
        else if (ev_lo8 < eligible_min_mm || ev_hi8 > eligible_max_mm)
            ev_status = ST_PENDING;    // straddles: the whole segment is unproven
        else if (!ev_meas)
            ev_status = ST_PENDING;    // not attributable to this physical piece
        else if (!ev_have_slot)
            ev_status = ST_PENDING;    // cannot promise uniqueness
        else if (rt_valid)
            ev_status = ST_PENDING;    // one unredeemed catch already waits
        else
            ev_status = ST_OK;
    end

    // ---- reprint lookup ------------------------------------------------------
    reg        rp_found;
    reg signed [7:0] rp_lo, rp_hi;
    reg [7:0]  rp_seq;
    reg [1:0]  rp_hold;
    always @(*) begin
        rp_found = 1'b0; rp_lo = 8'sd0; rp_hi = 8'sd0;
        rp_seq = 8'd0; rp_hold = 2'd0;
        for (i = 0; i < UTAB; i = i + 1) begin
            if (!rp_found && u_valid[i] && (u_mark[i] == physical_mark) &&
                (u_piece[i] == physical_piece)) begin
                rp_found  = 1'b1;
                rp_lo     = u_lo[i];
                rp_hi     = u_hi[i];
                rp_seq    = u_seq[i];
                rp_hold   = u_hold[i];
            end
        end
    end

    // =========================================================================
    // single push / pop decision for the print queue
    // =========================================================================
    reg        push_req, push_reprint;
    reg [7:0]  push_mark, push_piece, push_seq;
    reg        push_hold_is_actual;
    reg [1:0]  push_holder;
    reg signed [7:0] push_lo, push_hi;
    reg [3:0]  push_flags;
    reg        pop_req;

    wire q_full  = (q_count == QDEPTH[2:0]);
    wire can_push = !q_full;

    always @(*) begin
        push_req = 1'b0; push_reprint = 1'b0;
        push_mark = 8'd0; push_piece = 8'd0; push_seq = 8'd0;
        push_holder = 2'd0; push_hold_is_actual = 1'b0;
        push_lo = 8'sd0; push_hi = 8'sd0; push_flags = 4'd0;

        if (clip_cmd && !print_only) begin
            if (ev_status == ST_OK) begin
                push_req = 1'b1;
                push_mark = physical_mark;
                push_piece = physical_piece;
                push_seq = seq_cur;
                push_holder = new_holder;
                push_hold_is_actual = 1'b1;
                push_lo = ev_lo8;
                push_hi = ev_hi8;
                push_flags = {1'b0, anch_cyc_amb, ev_wrapf, cross_gen_ok};
            end
        end else if (clip_cmd && print_only) begin
            if (rp_found) begin
                push_req = 1'b1; push_reprint = 1'b1;
                push_mark = physical_mark;
                push_piece = physical_piece;
                push_seq = rp_seq;
                push_holder = rp_hold;
                push_lo = rp_lo; push_hi = rp_hi;
                push_flags = 4'b1000;
            end
        end else if (rt_valid) begin
            push_req = 1'b1; push_reprint = rt_reprint;
            push_mark = rt_mark; push_piece = rt_piece;
            push_seq = rt_seq; push_holder = rt_holder;
            push_lo = rt_lo; push_hi = rt_hi;
            push_flags = rt_flags;
        end

        pop_req = print_take && print_ready;
    end

    wire push_fire = push_req && can_push;
    wire pop_fire  = pop_req;

    // =========================================================================
    // print head
    // =========================================================================
    wire [1:0] h_holder = q_hold[q_head];
    wire [7:0] h_mark   = q_mark[q_head];
    wire [7:0] h_piece  = q_piece[q_head];
    wire signed [7:0] h_lo = q_lo[q_head];
    wire signed [7:0] h_hi = q_hi[q_head];
    wire [7:0] h_seq    = q_seq[q_head];
    wire [3:0] h_flags  = q_flags[q_head];

    wire win_sel  = (h_holder == 2'd1) ? window_clip[0] :
                    (h_holder == 2'd2) ? window_clip[1] : 1'b0;
    wire win_prog = (window_close_tick != 16'd0) &&
                    (window_close_tick >= window_open_tick);
    wire in_time  = (tick >= window_open_tick) && (tick <= window_close_tick);
    assign window_ok = win_prog && in_time && win_sel;

    assign print_ready   = q_valid[q_head];
    assign print_req     = print_ready && window_ok && ~stop_hold;
    assign print_stalled = (print_ready && ~print_req) || rt_valid;
    assign print_holder  = h_holder;
    assign print_mark    = h_mark;
    assign print_piece   = h_piece;
    assign print_lo_mm   = h_lo;
    assign print_hi_mm   = h_hi;
    assign print_seq     = h_seq;
    assign print_flags   = h_flags;
    assign print_count   = q_count;

    assign hold_valid = rt_valid | tail_valid;
    assign hold_lo_mm = rt_valid ? rt_lo : tail_lo;
    assign hold_hi_mm = rt_valid ? rt_hi : tail_hi;

    // =========================================================================
    // sequencer
    // =========================================================================
    always @(posedge system_clk) begin
        if (cold) begin
            ga_s1 <= 6'd0; ga_s2 <= 6'd0; gb_s1 <= 6'd0; gb_s2 <= 6'd0;
            ra_s1 <= 1'b0; ra_s2 <= 1'b0; ra_s3 <= 1'b0;
            rb_s1 <= 1'b0; rb_s2 <= 1'b0; rb_s3 <= 1'b0;
            gn_s1 <= 3'd0; gn_s2 <= 3'd0; last_gen <= 3'd0;
            ha_s1 <= 1'b0; ha_s2 <= 1'b0; ha_s3 <= 1'b0;
            hb_s1 <= 1'b0; hb_s2 <= 1'b0; hb_s3 <= 1'b0;
            ca_s1 <= 1'b0; ca_s2 <= 1'b0; ca_s3 <= 1'b0;
            cb_s1 <= 1'b0; cb_s2 <= 1'b0; cb_s3 <= 1'b0;
            ida_1 <= 8'd0; ida_2 <= 8'd0; idb_1 <= 8'd0; idb_2 <= 8'd0;
            pca_1 <= 8'd0; pca_2 <= 8'd0; pcb_1 <= 8'd0; pcb_2 <= 8'd0;

            a_ready <= 1'b0; b_ready <= 1'b0;
            a_settle <= 2'd3; b_settle <= 2'd3;
            last_a <= 6'd0; last_b <= 6'd0;
            pos_a <= 16'sd0; pos_b <= 16'sd0;
            pos_a_h1 <= 16'sd0;
            pos_b_h1 <= 16'sd0;
            dir_a <= 1'b1; dir_b <= 1'b1;
            epoch_a <= 8'd0; epoch_b <= 8'd0;
            wrap_a <= 1'b0; wrap_b <= 1'b0;
            epoch_pulse_a <= 1'b0; epoch_pulse_b <= 1'b0;

            anch_a_v <= 1'b0; anch_b_v <= 1'b0;
            anch_a_p <= 16'sd0; anch_b_p <= 16'sd0;
            anch_a_lo <= 16'sd0; anch_a_hi <= 16'sd0;
            anch_b_lo <= 16'sd0; anch_b_hi <= 16'sd0;
            anch_a_e <= 8'd0; anch_b_e <= 8'd0;
            anch_valid <= 1'b0;
            anch_mark <= 8'd0; anch_piece <= 8'd0;
            anch_hold <= 2'd0; anch_cyc_amb <= 1'b0; anch_used <= 1'b0;
            resume_pending <= 1'b0;
            cross_gen_ok <= 1'b0;
            pre_tag_valid <= 1'b0;
            pre_tag_id <= 8'd0; pre_tag_piece <= 8'd0;
            cm_valid <= 1'b0; cm_id <= 8'd0; cm_piece <= 8'd0;
            seg_wrap <= 8'd0;
            actual_holder <= 2'd0;

            pa_v <= 1'b0; pb_v <= 1'b0;
            pa_id <= 8'd0; pb_id <= 8'd0;
            pa_piece <= 8'd0; pb_piece <= 8'd0;
            pa_p <= 16'sd0; pb_p <= 16'sd0;
            pa_lo <= 16'sd0; pb_lo <= 16'sd0;
            pa_hi <= 16'sd0; pb_hi <= 16'sd0;
            pa_e <= 8'd0; pb_e <= 8'd0;
            pa_t <= 16'd0; pb_t <= 16'd0;

            q_valid <= {QDEPTH{1'b0}};
            q_head <= 2'd0; q_tail <= 2'd0; q_count <= 3'd0;
            for (i = 0; i < QDEPTH; i = i + 1) begin
                q_mark[i] <= 8'd0; q_piece[i] <= 8'd0; q_hold[i] <= 2'd0;
                q_lo[i] <= 8'sd0; q_hi[i] <= 8'sd0; q_seq[i] <= 8'd0;
                q_flags[i] <= 4'd0;
            end
            u_valid <= {UTAB{1'b0}};
            for (i = 0; i < UTAB; i = i + 1) begin
                u_mark[i] <= 8'd0; u_piece[i] <= 8'd0; u_hold[i] <= 2'd0;
                u_lo[i] <= 8'sd0; u_hi[i] <= 8'sd0; u_seq[i] <= 8'd0;
            end
            rt_valid <= 1'b0; rt_reprint <= 1'b0;
            rt_mark <= 8'd0; rt_piece <= 8'd0;
            rt_lo <= 8'sd0; rt_hi <= 8'sd0; rt_seq <= 8'd0;
            rt_holder <= 2'd0; rt_flags <= 4'd0;
            tail_valid <= 1'b0; tail_lo <= 8'sd0; tail_hi <= 8'sd0;
            seq_cur <= 8'd0;
            tick <= 16'd0; win_prev <= 1'b0;
            stop_hold <= 1'b0; stop_cnt <= 3'd0;
            fcnt <= 8'd0; eca <= 8'd0; ecb <= 8'd0; freq_done <= 1'b0;
            freq_ok <= 1'b0; freq_alarm <= 1'b0;

            issue_event <= 1'b0; issue_valid <= 1'b0;
            issue_status <= ST_PENDING;
            issue_holder <= 2'd0; issue_mark <= 8'd0; issue_piece <= 8'd0;
            issue_lo_mm <= 8'sd0; issue_hi_mm <= 8'sd0; issue_seq <= 8'd0;
            issue_cross <= 1'b0; issue_wrap <= 1'b0;
            issue_ambig <= 1'b0; issue_reprint <= 1'b0;
            join_valid <= 1'b0; join_ok <= 1'b0; join_pending <= 1'b0;
            join_meas <= 1'b0;
            join_lo_mm <= 8'sd0; join_hi_mm <= 8'sd0;
            join_cross <= 1'b0; join_ambig <= 1'b0;
            conflict_alarm <= 1'b0; lag_alarm <= 1'b0; glitch_alarm <= 1'b0;
            print_window_miss <= 1'b0;
        end else begin
            // ------------------------------------------------- default pulses
            wrap_a <= 1'b0; wrap_b <= 1'b0;
            epoch_pulse_a <= 1'b0; epoch_pulse_b <= 1'b0;
            issue_event <= 1'b0; issue_valid <= 1'b0; issue_reprint <= 1'b0;
            join_valid <= 1'b0; join_ok <= 1'b0; join_pending <= 1'b0;
            join_meas <= 1'b0;
            print_window_miss <= 1'b0;
            conflict_alarm <= 1'b0;

            tick <= tick + 16'd1;

            // ------------------------------------------------- synchronisers
            ga_s1 <= gray_a;  ga_s2 <= ga_s1;
            gb_s1 <= gray_b;  gb_s2 <= gb_s1;
            ra_s1 <= reset_a; ra_s2 <= ra_s1; ra_s3 <= ra_s2;
            rb_s1 <= reset_b; rb_s2 <= rb_s1; rb_s3 <= rb_s2;
            gn_s1 <= generation_b; gn_s2 <= gn_s1;
            ha_s1 <= mark_hit_a; ha_s2 <= ha_s1; ha_s3 <= ha_s2;
            hb_s1 <= mark_hit_b; hb_s2 <= hb_s1; hb_s3 <= hb_s2;
            ida_1 <= mark_id_a;    ida_2 <= ida_1;
            idb_1 <= mark_id_b;    idb_2 <= idb_1;
            pca_1 <= mark_piece_a; pca_2 <= pca_1;
            pcb_1 <= mark_piece_b; pcb_2 <= pcb_1;

            pos_a_h1 <= pos_a;
            pos_b_h1 <= pos_b;

            // ------------------------------------------------- clock health
            ca_s1 <= clk_a; ca_s2 <= ca_s1; ca_s3 <= ca_s2;
            cb_s1 <= clk_b; cb_s2 <= cb_s1; cb_s3 <= cb_s2;
            if (ca_s2 && !ca_s3) eca <= eca + 8'd1;
            if (cb_s2 && !cb_s3) ecb <= ecb + 8'd1;
            if (fcnt == 8'd63) begin
                fcnt <= 8'd0;
                if (!freq_done) begin
                    freq_done <= 1'b1;
                    if (eca < FMIN_A || eca > FMAX_A ||
                        ecb < FMIN_B || ecb > FMAX_B)
                        freq_alarm <= 1'b1;
                    else
                        freq_ok <= 1'b1;
                end
                eca <= 8'd0; ecb <= 8'd0;
            end else begin
                fcnt <= fcnt + 8'd1;
            end

            // ------------------------------------------------- epochs
            // A: optional local reset.  Cold clears everything anyway.
            if (ra_s2 && ~ra_s3) begin
                epoch_a <= epoch_a + 8'd1;
                epoch_pulse_a <= 1'b1;
                pos_a <= 16'sd0; last_a <= 6'd0;
                pos_a_h1 <= 16'sd0;
                a_ready <= 1'b0; a_settle <= 2'd2;
                anch_a_v <= 1'b0;
                if (cm_valid) begin
                    pre_tag_valid <= 1'b1;
                    pre_tag_id <= cm_id;
                    pre_tag_piece <= cm_piece;
                end
                anch_valid <= 1'b0;
                resume_pending <= 1'b1;
                cross_gen_ok <= 1'b0;
                seg_wrap <= 8'd0;
            end

            // B: the generation counter increments exactly once per local
            // reset round, so it is the epoch source.  A bare reset edge still
            // invalidates the position but must not double-count the epoch.
            if (gn_s2 != last_gen) begin
                last_gen <= gn_s2;
                epoch_b <= epoch_b + 8'd1;
                epoch_pulse_b <= 1'b1;
                pos_b <= 16'sd0; last_b <= 6'd0;
                pos_b_h1 <= 16'sd0;
                b_ready <= 1'b0; b_settle <= 2'd2;
                anch_b_v <= 1'b0;
                if (cm_valid) begin
                    pre_tag_valid <= 1'b1;
                    pre_tag_id <= cm_id;
                    pre_tag_piece <= cm_piece;
                end
                anch_valid <= 1'b0;
                resume_pending <= 1'b1;
                cross_gen_ok <= 1'b0;
                seg_wrap <= 8'd0;
            end else if (rb_s2 && ~rb_s3) begin
                // local zero without a new generation: never a wrap, never a
                // cross-generation handoff
                pos_b <= 16'sd0; last_b <= 6'd0;
                pos_b_h1 <= 16'sd0;
                b_ready <= 1'b0; b_settle <= 2'd2;
                anch_b_v <= 1'b0;
                if (cm_valid) begin
                    pre_tag_valid <= 1'b1;
                    pre_tag_id <= cm_id;
                    pre_tag_piece <= cm_piece;
                end
                anch_valid <= 1'b0;
                resume_pending <= 1'b1;
                cross_gen_ok <= 1'b0;
                seg_wrap <= 8'd0;
            end

            // ------------------------------------------------- position
            if (!a_ready) begin
                if (a_settle != 2'd0) a_settle <= a_settle - 2'd1;
                else begin
                    last_a <= bin_a;
                    a_ready <= 1'b1;
                end
            end else if (bin_a != last_a) begin
                if (bin_a == last_a + 6'd1) begin
                    pos_a <= pos_a + 16'sd1;
                    dir_a <= 1'b1;
                    if (last_a == 6'd63) begin
                        wrap_a <= 1'b1;
                        if (anch_valid) seg_wrap <= seg_wrap + 8'd1;
                    end
                    last_a <= bin_a;
                end else if (bin_a == last_a - 6'd1) begin
                    pos_a <= pos_a - 16'sd1;
                    dir_a <= 1'b0;
                    if (last_a == 6'd0) begin
                        wrap_a <= 1'b1;
                        if (anch_valid) seg_wrap <= seg_wrap + 8'd1;
                    end
                    last_a <= bin_a;
                end else begin
                    glitch_alarm <= 1'b1;   // a Gray counter steps by one only
                end
            end

            if (!b_ready) begin
                if (b_settle != 2'd0) b_settle <= b_settle - 2'd1;
                else begin
                    last_b <= bin_b;
                    b_ready <= 1'b1;
                end
            end else if (bin_b != last_b) begin
                if (bin_b == last_b + 6'd1) begin
                    pos_b <= pos_b + 16'sd1;
                    dir_b <= 1'b1;
                    if (last_b == 6'd63) begin
                        wrap_b <= 1'b1;
                        if (anch_valid) seg_wrap <= seg_wrap + 8'd1;
                    end
                    last_b <= bin_b;
                end else if (bin_b == last_b - 6'd1) begin
                    pos_b <= pos_b - 16'sd1;
                    dir_b <= 1'b0;
                    if (last_b == 6'd0) begin
                        wrap_b <= 1'b1;
                        if (anch_valid) seg_wrap <= seg_wrap + 8'd1;
                    end
                    last_b <= bin_b;
                end else begin
                    glitch_alarm <= 1'b1;
                end
            end

            // ------------------------------------------------- lone expiry
            if (pa_v && ~a_hit && ((tick - pa_t) > LAG_CYCLES)) begin
                pa_v <= 1'b0;
                lag_alarm <= 1'b1;
            end
            if (pb_v && ~b_hit && ((tick - pb_t) > LAG_CYCLES)) begin
                pb_v <= 1'b0;
                lag_alarm <= 1'b1;
            end

            // ------------------------------------------------- common tag
            if (same_conflict) begin
                pa_v <= 1'b0; pb_v <= 1'b0;
                conflict_alarm <= 1'b1;
                join_valid <= 1'b1;
                join_ok <= 1'b0;
                join_pending <= 1'b1;
                join_meas <= 1'b0;
                join_lo_mm <= 8'sd0; join_hi_mm <= 8'sd0;
                join_cross <= cross_gen_ok;
                join_ambig <= 1'b1;
            end else if (tag_ev) begin
                pa_v <= 1'b0; pb_v <= 1'b0;

                join_valid   <= 1'b1;
                join_ok      <= tag_pair_ok;
                join_pending <= ~tag_pair_ok;
                join_meas    <= join_meas_c;
                join_lo_mm   <= join_meas_c ? clamp8s(join_lo) : 8'sd0;
                join_hi_mm   <= join_meas_c ? clamp8s(join_hi) : 8'sd0;
                join_cross   <= tg_cross_match;
                join_ambig   <= tg_amb;

                if (tg_cross_match) cross_gen_ok <= 1'b1;
                resume_pending <= 1'b0;
                lag_alarm <= 1'b0;

                if (reanchor && tag_pair_ok) begin
                    anch_a_v <= 1'b1; anch_b_v <= 1'b1;
                    anch_a_p <= tg_pa; anch_b_p <= tg_pb;
                    anch_a_lo <= tg_pa_lo; anch_a_hi <= tg_pa_hi;
                    anch_b_lo <= tg_pb_lo; anch_b_hi <= tg_pb_hi;
                    anch_a_e <= tg_ea; anch_b_e <= tg_eb;
                    anch_valid <= 1'b1;
                    anch_mark <= tg_id; anch_piece <= tg_piece;
                    anch_hold <= actual_holder;
                    anch_cyc_amb <= tg_amb;
                    anch_used <= 1'b0;
                    cm_valid <= 1'b1; cm_id <= tg_id; cm_piece <= tg_piece;
                    seg_wrap <= 8'd0;
                end
            end else begin
                if (a_hit) begin
                    pa_v <= 1'b1;
                    pa_id <= ida_2; pa_piece <= pca_2;
                    pa_p <= pos_a_next;
                    pa_lo <= pa_lo_c; pa_hi <= pa_hi_c;
                    pa_e <= epoch_a;
                    pa_t <= tick;
                end
                if (b_hit) begin
                    pb_v <= 1'b1;
                    pb_id <= idb_2; pb_piece <= pcb_2;
                    pb_p <= pos_b_next;
                    pb_lo <= pb_lo_c; pb_hi <= pb_hi_c;
                    pb_e <= epoch_b;
                    pb_t <= tick;
                end
            end

            // ------------------------------------------------- stop-once
            if (stop_once) begin
                stop_hold <= 1'b1;
                stop_cnt <= 3'd4;
                if (rt_valid) begin
                    tail_valid <= 1'b1;
                    tail_lo <= rt_lo; tail_hi <= rt_hi;
                end else if (print_ready) begin
                    tail_valid <= 1'b1;
                    tail_lo <= h_lo; tail_hi <= h_hi;
                end else if (ev_geom) begin
                    tail_valid <= 1'b1;
                    tail_lo <= ev_lo8; tail_hi <= ev_hi8;
                end else begin
                    tail_valid <= 1'b0;
                end
            end else if (stop_cnt != 3'd0) begin
                stop_cnt <= stop_cnt - 3'd1;
                if (stop_cnt == 3'd1) stop_hold <= 1'b0;
            end

            // ------------------------------------------------- clip catch
            if (clip_cmd) begin
                issue_event <= 1'b1;
                issue_holder <= new_holder;
                issue_mark <= physical_mark;
                issue_piece <= physical_piece;
                issue_lo_mm <= ev_lo8;
                issue_hi_mm <= ev_hi8;
                issue_ambig <= anch_cyc_amb;
                issue_wrap <= ev_wrapf;
                issue_cross <= cross_gen_ok;

                if (!print_only) begin
                    // the physical catch really moved the clamp
                    actual_holder <= new_holder;
                    issue_status <= ev_status;
                    issue_seq <= seq_cur;
                    tail_valid <= 1'b0;

                    if (ev_status == ST_OK) begin
                        u_valid[ev_slot] <= 1'b1;
                        u_mark[ev_slot] <= physical_mark;
                        u_piece[ev_slot] <= physical_piece;
                        u_hold[ev_slot] <= new_holder;
                        u_lo[ev_slot] <= ev_lo8;
                        u_hi[ev_slot] <= ev_hi8;
                        u_seq[ev_slot] <= seq_cur;
                        issue_valid <= 1'b1;
                        anch_used <= 1'b1;
                        seq_cur <= seq_cur + 8'd1;

                        if (!can_push) begin
                            rt_valid  <= 1'b1;
                            rt_reprint<= 1'b0;
                            rt_mark   <= physical_mark;
                            rt_piece  <= physical_piece;
                            rt_holder <= new_holder;
                            rt_lo     <= ev_lo8;
                            rt_hi     <= ev_hi8;
                            rt_seq    <= seq_cur;
                            rt_flags  <= {1'b0, anch_cyc_amb, ev_wrapf,
                                          cross_gen_ok};
                        end
                    end else if (ev_status == ST_PENDING && ev_geom) begin
                        // hold the still-possible tail for the next operator
                        tail_valid <= 1'b1;
                        tail_lo <= ev_lo8;
                        tail_hi <= ev_hi8;
                    end
                end else begin
                    // print-only reproduces an already issued ticket; it never
                    // moves the clamp and never creates a new physical line
                    if (rp_found) begin
                        issue_status  <= ST_REPLAY;
                        issue_reprint <= 1'b1;
                        issue_seq     <= rp_seq;
                        issue_lo_mm   <= rp_lo;
                        issue_hi_mm   <= rp_hi;
                        if (!can_push) begin
                            rt_valid  <= 1'b1;
                            rt_reprint<= 1'b1;
                            rt_mark   <= physical_mark;
                            rt_piece  <= physical_piece;
                            rt_holder <= rp_hold;
                            rt_lo     <= rp_lo;
                            rt_hi     <= rp_hi;
                            rt_seq    <= rp_seq;
                            rt_flags  <= 4'b1000;
                        end
                    end else begin
                        issue_status <= ST_PENDING;
                        issue_seq    <= seq_cur;
                        issue_lo_mm  <= 8'sd0;
                        issue_hi_mm  <= 8'sd0;
                    end
                end
            end

            // ------------------------------------------------- queue update
            // A single writer: one push source per cycle (clip or retry) and
            // one pop.  A push is only allowed while the queue is not full, so
            // it never targets the entry being popped.
            if (push_fire) begin
                q_mark[q_tail]  <= push_mark;
                q_piece[q_tail] <= push_piece;
                q_hold[q_tail]  <= push_holder;
                q_lo[q_tail]    <= push_lo;
                q_hi[q_tail]    <= push_hi;
                q_seq[q_tail]   <= push_seq;
                q_flags[q_tail] <= push_flags;
                q_valid[q_tail] <= 1'b1;
                q_tail <= q_tail + 2'd1;
                if (push_hold_is_actual || push_reprint || rt_valid)
                    rt_valid <= 1'b0;
            end
            if (pop_fire) begin
                q_valid[q_head] <= 1'b0;
                q_head <= q_head + 2'd1;
            end
            case ({push_fire, pop_fire})
                2'b10:   q_count <= q_count + 3'd1;
                2'b01:   q_count <= q_count - 3'd1;
                default: q_count <= q_count;
            endcase

            // ------------------------------------------------- print take
            // A take with nothing at the head never completes an old ticket
            // and never fabricates a physical handoff.

            // ------------------------------------------------- window miss
            if (print_ready && ~print_take && win_prev && ~window_ok)
                print_window_miss <= 1'b1;
            win_prev <= window_ok;
        end
    end

endmodule
