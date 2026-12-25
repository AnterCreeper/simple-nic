// nic_tx_mover_core.x — TX data mover control core (DSLX).
//
// Frame flow: SQ0 descriptor -> ebuf admission (phv/gnt) -> window-beat
// block reads on the dma-engine read port (relax=0, in-order responses)
// -> ordered BUF_BYTES word stream into ebuf -> CQ0 completion.
//
// This core owns only narrow control state: descriptor context, the op
// issue loop, error/completion bookkeeping, and the frame tag. All wide
// data (beat split, word FIFO, ebuf stream) lives in the SystemVerilog
// wrapper (nic_tx_mover_wb.v), which the core drives through a small
// command queue:
//
//   STREAM{bytes}:   stream a clean frame of <bytes> to ebuf.
//   ERRBEAT:         emit one poisoned dat beat (err=1, last=1).
//   DISCARD{ops}:    drop response beats until <ops> op-closes (last
//                    beats, real or synthetic per R5) have arrived since
//                    frame start.
//
// Wrapper -> core is one always-valid status word (staleness-safe):
//   sts = {err_cause[9:7], err_seen[6], done_seq[5:2], cmd_ok[1],
//          req_ok[0]}
// req_ok/cmd_ok are margin-accounted "sink has room" bits (the wrapper
// absorbs in-flight sends from the pipeline feedback window); done_seq
// is a monotonically increasing count of retired wrapper commands, so
// the core never acts on a stale busy level.
//
// The frame tag is a uniqueness tag only: any start value works, it
// travels with the phv/dat records and never crosses modules.

import std;

// ---- constants ----
const OP_BYTES = u14:128;            // bytes per read op (port len is u8)
const OP_BEATS = u7:8;               // BEAT_BYTES(16) beats per op
const FRAME_MAX = u14:9000;

const FSM_IDLE = u4:0;
const FSM_PHV = u4:1;
const FSM_GNT = u4:2;
const FSM_RUN = u4:3;
const FSM_EBEAT = u4:4;
const FSM_EBW = u4:5;
const FSM_EDISC = u4:6;
const FSM_CPL = u4:7;
const FSM_DRAIN = u4:8;
const FSM_SEG = u4:9;                // accumulating gather segments
const MAX_SEG = u4:8;                // segments per frame (segment table depth)

const CMD_STREAM = u2:0;
const CMD_ERRBEAT = u2:1;
const CMD_DISCARD = u2:2;

const CAUSE_REJECT = u3:4;           // descriptor rejected

// ---- channel payload structs (XLS packs the FIRST field at the MSB) ----
struct Req { len: u8, addr: u64 }
struct Cmd { kind: u2, arg: u14 }
struct Phv { csum_off: u8, csum_start: u8, csum_en: u1, len: u14, ctag: u8 }

struct TxS {
    fsm: u4,
    addr: u64,
    len: u14,                        // frame total (sum of gather segments)
    csum_en: u1,
    csum_start: u8,
    csum_off: u8,
    cookie: u32,
    ctag: u8,
    issued_b: u14,                   // payload bytes issued (frame)
    issued_ops: u7,                  // ops issued (<= 86)
    cmds_sent: u4,                   // wrapper commands issued
    err: u1,
    cause: u3,
    streamed: u1,
    // gather: one frame = up to MAX_SEG records; the first record's len is
    // the frame total, every record's len is its own segment length, and
    // bit 78 (MORE) says another segment follows.
    nseg: u4,
    cur: u4,                         // segment being issued
    seg_off: u14,                    // bytes issued in the current segment
    cpl_idx: u4,                     // next completion to emit
    // Packed vectors, not unpacked arrays: XLS emits whole-array
    // assignments for the latter and icarus cannot elaborate those
    // ("Assignment to an entire array ... not yet supported"). DSLX has no
    // dynamic bit slices either, so access goes through the mux-chain
    // helpers below.
    seg_addr: uN[512],
    seg_len: uN[112],
    seg_cookie: uN[256],
}

struct TxI {
    rec_v: u1,
    rec: uN[128],
    gnt_v: u1,
    req_ok: u1,
    cmd_ok: u1,
    done_seq: u4,
    err_seen: u1,
    err_cause: u3,
}

struct TxO {
    req_v: u1,
    req: Req,
    cmd_v: u1,
    cmd: Cmd,
    phv_v: u1,
    phv: Phv,
    cpl_v: u1,
    cpl: uN[128],
}

fn tx_idle() -> TxS {
    TxS {
        fsm: FSM_IDLE, addr: u64:0, len: u14:0,
        csum_en: u1:0, csum_start: u8:0, csum_off: u8:0, cookie: u32:0,
        ctag: u8:0, issued_b: u14:0, issued_ops: u7:0, cmds_sent: u4:0,
        err: u1:0, cause: u3:0, streamed: u1:0,
        nseg: u4:0, cur: u4:0, seg_off: u14:0, cpl_idx: u4:0,
        seg_addr: uN[512]:0,
        seg_len: uN[112]:0,
        seg_cookie: uN[256]:0,
    }
}

fn tx_idle_out() -> TxO {
    TxO {
        req_v: u1:0, req: Req { len: u8:0, addr: u64:0 },
        cmd_v: u1:0, cmd: Cmd { kind: CMD_STREAM, arg: u14:0 },
        phv_v: u1:0,
        phv: Phv { csum_off: u8:0, csum_start: u8:0, csum_en: u1:0,
                   len: u14:0, ctag: u8:0 },
        cpl_v: u1:0, cpl: uN[128]:0,
    }
}

// Per-record checks: non-zero length within the frame cap, and checksum
// metadata only when explicitly enabled (arbitrary 1-byte address
// alignment is supported).
fn rec_bad(rec: uN[128]) -> u1 {
    ((rec[79:80] == u1:0 && rec[80:96] != u16:0) ||
     rec[64:78] == u14:0 || rec[64:78] > FRAME_MAX) as u1
}

fn csum_oob(en: u1, start: u8, off: u8, total: u14) -> u1 {
    (en == u1:1 &&
     (start as u15 + off as u15 + u15:2) > (total as u15)) as u1
}

// ---- packed-table access (literal slice bounds; see the struct comment) ----
fn rd64(x: uN[512], i: u4) -> u64 {
    if i == u4:0 { x[0:64] } else if i == u4:1 { x[64:128] }
    else if i == u4:2 { x[128:192] } else if i == u4:3 { x[192:256] }
    else if i == u4:4 { x[256:320] } else if i == u4:5 { x[320:384] }
    else if i == u4:6 { x[384:448] } else { x[448:512] }
}

fn wr64(x: uN[512], i: u4, v: u64) -> uN[512] {
    if i == u4:0 { bit_slice_update(x, u32:0, v) }
    else if i == u4:1 { bit_slice_update(x, u32:64, v) }
    else if i == u4:2 { bit_slice_update(x, u32:128, v) }
    else if i == u4:3 { bit_slice_update(x, u32:192, v) }
    else if i == u4:4 { bit_slice_update(x, u32:256, v) }
    else if i == u4:5 { bit_slice_update(x, u32:320, v) }
    else if i == u4:6 { bit_slice_update(x, u32:384, v) }
    else { bit_slice_update(x, u32:448, v) }
}

fn rd14(x: uN[112], i: u4) -> u14 {
    if i == u4:0 { x[0:14] } else if i == u4:1 { x[14:28] }
    else if i == u4:2 { x[28:42] } else if i == u4:3 { x[42:56] }
    else if i == u4:4 { x[56:70] } else if i == u4:5 { x[70:84] }
    else if i == u4:6 { x[84:98] } else { x[98:112] }
}

fn wr14(x: uN[112], i: u4, v: u14) -> uN[112] {
    if i == u4:0 { bit_slice_update(x, u32:0, v) }
    else if i == u4:1 { bit_slice_update(x, u32:14, v) }
    else if i == u4:2 { bit_slice_update(x, u32:28, v) }
    else if i == u4:3 { bit_slice_update(x, u32:42, v) }
    else if i == u4:4 { bit_slice_update(x, u32:56, v) }
    else if i == u4:5 { bit_slice_update(x, u32:70, v) }
    else if i == u4:6 { bit_slice_update(x, u32:84, v) }
    else { bit_slice_update(x, u32:98, v) }
}

fn rd32(x: uN[256], i: u4) -> u32 {
    if i == u4:0 { x[0:32] } else if i == u4:1 { x[32:64] }
    else if i == u4:2 { x[64:96] } else if i == u4:3 { x[96:128] }
    else if i == u4:4 { x[128:160] } else if i == u4:5 { x[160:192] }
    else if i == u4:6 { x[192:224] } else { x[224:256] }
}

fn wr32(x: uN[256], i: u4, v: u32) -> uN[256] {
    if i == u4:0 { bit_slice_update(x, u32:0, v) }
    else if i == u4:1 { bit_slice_update(x, u32:32, v) }
    else if i == u4:2 { bit_slice_update(x, u32:64, v) }
    else if i == u4:3 { bit_slice_update(x, u32:96, v) }
    else if i == u4:4 { bit_slice_update(x, u32:128, v) }
    else if i == u4:5 { bit_slice_update(x, u32:160, v) }
    else if i == u4:6 { bit_slice_update(x, u32:192, v) }
    else { bit_slice_update(x, u32:224, v) }
}

// Sum of the first `n` segment lengths, wide enough not to wrap.
fn seg_sum(lens: uN[112], n: u4) -> u18 {
    (if u4:0 < n { rd14(lens, u4:0) as u18 } else { u18:0 }) +
    (if u4:1 < n { rd14(lens, u4:1) as u18 } else { u18:0 }) +
    (if u4:2 < n { rd14(lens, u4:2) as u18 } else { u18:0 }) +
    (if u4:3 < n { rd14(lens, u4:3) as u18 } else { u18:0 }) +
    (if u4:4 < n { rd14(lens, u4:4) as u18 } else { u18:0 }) +
    (if u4:5 < n { rd14(lens, u4:5) as u18 } else { u18:0 }) +
    (if u4:6 < n { rd14(lens, u4:6) as u18 } else { u18:0 }) +
    (if u4:7 < n { rd14(lens, u4:7) as u18 } else { u18:0 })
}

// `last` is bit 95 of the completion record (the old single-record path
// always sets it, so an old driver simply ignores the bit).
fn cpl_record(cookie: u32, err: u1, cause: u3, len: u14, addr: u64,
               last: u1) -> uN[128] {
    cookie ++ last ++ err ++ u11:0 ++ cause ++ u2:0 ++ len ++ addr
}

// Pure one-activation transition. rec/gnt consumption and phv/cpl issue
// are blocking channel ops in the proc (an unready partner stalls and
// retries the activation, so the transition is simply re-computed);
// req/cmd are send_if-style offers gated on the wrapper's
// margin-accounted ok bits.
fn tx_step(s: TxS, i: TxI) -> (TxS, TxO) {
    let o0 = tx_idle_out();
    // if/else chain (not match): XLS lowers match on the state register
    // to unpacked-array LUTs that icarus cannot elaborate.
    if s.fsm == FSM_IDLE {
        if i.rec_v == u1:1 {
            let bad0 = rec_bad(i.rec);
            let len = i.rec[64:78];
            let more = i.rec[78:79];
            let csum_bad = if more == u1:0 {
                csum_oob(i.rec[79:80], i.rec[80:88], i.rec[88:96], len)
            } else { u1:0 };
            let bad = (bad0 | csum_bad) as u1;
            let ns = TxS {
                addr: i.rec[0:64],
                // a single record is the whole frame; more segments extend it
                len: if bad == u1:1 { u14:0 } else { len },
                csum_en: i.rec[79:80],
                csum_start: i.rec[80:88],
                csum_off: i.rec[88:96],
                cookie: i.rec[96:128],
                err: bad,
                cause: if bad == u1:1 { CAUSE_REJECT } else { u3:0 },
                // per-frame progress must reset (cmds_sent/ctag/done_seq are
                // the cross-frame sync and are intentionally carried)
                issued_b: u14:0,
                issued_ops: u7:0,
                streamed: u1:0,
                nseg: u4:1,
                cur: u4:0,
                seg_off: u14:0,
                cpl_idx: u4:0,
                seg_addr: wr64(s.seg_addr, u4:0, i.rec[0:64]),
                seg_len: wr14(s.seg_len, u4:0,
                              if bad == u1:1 { u14:0 } else { len }),
                seg_cookie: wr32(s.seg_cookie, u4:0, i.rec[96:128]),
                fsm: if bad == u1:1 { FSM_CPL }
                     else if more == u1:1 { FSM_SEG } else { FSM_PHV },
                ..s
            };
            (ns, o0)
        } else {
            (s, o0)
        }
    } else if s.fsm == FSM_SEG {
        // Gather: every further record is one segment. Its len is that
        // segment's byte count, and the sum must match the frame total.
        if i.rec_v == u1:1 {
            let bad = (rec_bad(i.rec) | (i.rec[79:96] != u17:0)) as u1;
            let slen = i.rec[64:78];
            let more = i.rec[78:79];
            // a ninth segment cannot be taken: reject without touching the
            // table (the update would be out of bounds)
            let full = s.nseg == MAX_SEG;
            let bad1 = (bad | full) as u1;
            let nseg = if full { s.nseg } else { s.nseg + u4:1 };
            let idx = if full { u4:0 } else { s.nseg };
            let addrs = if full { s.seg_addr }
                        else { wr64(s.seg_addr, idx, i.rec[0:64]) };
            let lens = if full { s.seg_len }
                       else { wr14(s.seg_len, idx,
                                   if bad1 == u1:1 { u14:0 } else { slen }) };
            let cookies = if full { s.seg_cookie }
                          else { wr32(s.seg_cookie, idx, i.rec[96:128]) };
            let total = seg_sum(lens, nseg);
            let over = (total > (FRAME_MAX as u18)) as u1;
            let csum_bad = if more == u1:0 {
                csum_oob(s.csum_en, s.csum_start, s.csum_off, total as u14)
            } else { u1:0 };
            let bad2 = (bad1 | over | csum_bad) as u1;
            (TxS {
                err: (s.err | bad2) as u1,
                cause: if bad2 == u1:1 { CAUSE_REJECT } else { s.cause },
                nseg,
                // the frame total is the sum of the segments
                len: if bad2 == u1:1 { u14:0 } else { total as u14 },
                seg_addr: addrs,
                seg_len: lens,
                seg_cookie: cookies,
                fsm: if bad2 == u1:1 { FSM_CPL }
                     else if more == u1:1 { FSM_SEG } else { FSM_PHV },
                ..s
             }, o0)
        } else {
            (s, o0)
        }
    } else if s.fsm == FSM_PHV {
        // phv send is blocking in the proc: activation completion
        // implies acceptance.
        (TxS { fsm: FSM_GNT, ..s },
         TxO { phv_v: u1:1,
               phv: Phv { csum_off: s.csum_off, csum_start: s.csum_start,
                          csum_en: s.csum_en, len: s.len, ctag: s.ctag },
               ..o0 })
    } else if s.fsm == FSM_GNT {
        if i.gnt_v == u1:1 {
            (TxS { fsm: FSM_RUN, ..s }, o0)
        } else {
            (s, o0)
        }
    } else if s.fsm == FSM_RUN {
        let err_now = (s.err | i.err_seen) as u1;
        // Issue loop: stop at frame end or the first error. Slice each op
        // to the next 128B boundary (and never past segment end), so no
        // read ever crosses a 128B or 4 KiB boundary and all interior ops
        // of an unaligned segment are 128B-aligned.
        let cur_len = rd14(s.seg_len, s.cur);
        let seg_rem = cur_len - s.seg_off;
        let cur_addr = rd64(s.seg_addr, s.cur) + s.seg_off as u64;
        let room128 = u8:128 - (cur_addr[0:7] as u8);
        let issuing = s.issued_b < s.len && seg_rem != u14:0 &&
                      err_now == u1:0 && i.req_ok == u1:1;
        let oplen = if seg_rem >= (room128 as u14) { room128 }
                    else { seg_rem[0:8] };
        let issued_b = if issuing { s.issued_b + oplen as u14 }
                       else { s.issued_b };
        let issued_ops = if issuing { s.issued_ops + u7:1 }
                         else { s.issued_ops };
        let seg_off = if issuing { s.seg_off + oplen as u14 }
                      else { s.seg_off };
        let seg_done = seg_off == cur_len;
        let cur = if seg_done && (s.cur + u4:1) < s.nseg { s.cur + u4:1 }
                  else { s.cur };
        let seg_off_n = if seg_done { u14:0 } else { seg_off };
        // Stream command fires at frame start, NOT after the last read:
        // the wrapper's stream engine drains the word FIFO as responses
        // arrive, so the frame size is no longer bounded by pre-stream
        // buffering. The old all-issued-first order deadlocked past
        // ~2 KB: wq + beat skid + engine response buffers filled before
        // the STREAM command was ever sent, stalling the remaining read
        // requests forever (observed on hardware at 8986 B and in sim).
        let firing = s.streamed == u1:0 && i.cmd_ok == u1:1;
        let streamed = (s.streamed | firing) as u1;
        let cmds_sent = if firing { s.cmds_sent + u4:1 }
                        else { s.cmds_sent };
        let done = streamed == u1:1 && i.done_seq == cmds_sent;
        let ns = TxS {
            issued_b, issued_ops, cmds_sent, streamed,
            cur, seg_off: seg_off_n,
            err: err_now,
            cause: if s.err == u1:1 { s.cause } else { i.err_cause },
            fsm: if done {
                    if err_now == u1:1 { FSM_EBEAT } else { FSM_CPL }
                 } else { FSM_RUN },
            ..s
        };
        let o1 = TxO {
            req_v: issuing as u1,
            req: Req { len: oplen, addr: cur_addr },
            cmd_v: firing as u1,
            cmd: Cmd { kind: CMD_STREAM, arg: s.len },
            ..o0
        };
        (ns, o1)
    } else if s.fsm == FSM_EBEAT {
        if i.cmd_ok == u1:1 {
            (TxS { fsm: FSM_EBW, cmds_sent: s.cmds_sent + u4:1, ..s },
             TxO { cmd_v: u1:1,
                   cmd: Cmd { kind: CMD_ERRBEAT, arg: u14:0 }, ..o0 })
        } else {
            (s, o0)
        }
    } else if s.fsm == FSM_EBW {
        if i.done_seq == s.cmds_sent {
            (TxS { fsm: FSM_EDISC, ..s }, o0)
        } else {
            (s, o0)
        }
    } else if s.fsm == FSM_EDISC {
        if i.cmd_ok == u1:1 {
            (TxS { fsm: FSM_CPL, cmds_sent: s.cmds_sent + u4:1, ..s },
             TxO { cmd_v: u1:1,
                   cmd: Cmd { kind: CMD_DISCARD,
                              arg: s.issued_ops as u14 }, ..o0 })
        } else {
            (s, o0)
        }
    } else if s.fsm == FSM_CPL {
        // Blocking send in the proc (data plane is autonomous). One
        // completion per record consumed, so the SQ ring's credits stay
        // balanced; LAST marks the frame's final segment.
        let idx = s.cpl_idx;
        let last = (idx + u4:1 == s.nseg) as u1;
        (TxS { cpl_idx: idx + u4:1,
               fsm: if last == u1:1 {
                        if s.err == u1:1 && s.cmds_sent != u4:0 { FSM_DRAIN }
                        else { FSM_IDLE }
                    } else { FSM_CPL },
               ctag: if last == u1:1 { s.ctag + u8:1 } else { s.ctag },
               ..s },
         TxO { cpl_v: u1:1,
               cpl: cpl_record(rd32(s.seg_cookie, idx), s.err, s.cause,
                               rd14(s.seg_len, idx),
                               rd64(s.seg_addr, idx), last), ..o0 })
    } else if s.fsm == FSM_DRAIN {
        if i.done_seq == s.cmds_sent {
            (TxS { fsm: FSM_IDLE, ..s }, o0)
        } else {
            (s, o0)
        }
    } else {
        (tx_idle(), o0)
    }
}

// ---- proc: thin channel mapping over tx_step ----

proc TxCore {
    rec_r: chan<uN[128]> in;
    gnt_r: chan<u1> in;
    sts_r: chan<u16> in;
    req_s: chan<Req> out;
    cmd_s: chan<Cmd> out;
    phv_s: chan<Phv> out;
    cpl_s: chan<uN[128]> out;

    config(rec_r: chan<uN[128]> in, gnt_r: chan<u1> in,
           sts_r: chan<u16> in, req_s: chan<Req> out,
           cmd_s: chan<Cmd> out, phv_s: chan<Phv> out,
           cpl_s: chan<uN[128]> out) {
        (rec_r, gnt_r, sts_r, req_s, cmd_s, phv_s, cpl_s)
    }

    init { tx_idle() }

    next(s: TxS) {
        let tok = join();
        // Always-valid wrapper status (blocking recv is exact: the
        // wrapper drives it every cycle).
        let (tok, sts) = recv(tok, sts_r);
        // A gather frame takes several records: the first in IDLE, the
        // rest while accumulating segments.
        let (tok, rec, rec_v) = recv_if_non_blocking(
            tok, rec_r, s.fsm == FSM_IDLE || s.fsm == FSM_SEG, uN[128]:0);
        let (tok, _, gnt_v) = recv_if_non_blocking(
            tok, gnt_r, s.fsm == FSM_GNT, u1:0);
        let i = TxI {
            rec_v, rec, gnt_v,
            req_ok: sts[0:1],
            cmd_ok: sts[1:2],
            done_seq: sts[2:6],
            err_seen: sts[6:7],
            err_cause: sts[7:10],
        };
        let (ns, o) = tx_step(s, i);
        let tok = send_if(tok, req_s, o.req_v == u1:1, o.req);
        let tok = send_if(tok, cmd_s, o.cmd_v == u1:1, o.cmd);
        // phv/cpl are intended-blocking sends: their partners may stall
        // arbitrarily; the data plane never depends on these phases.
        let tok = send_if(tok, phv_s, o.phv_v == u1:1, o.phv);
        let tok = send_if(tok, cpl_s, o.cpl_v == u1:1, o.cpl);
        ns
    }
}

// ---- tests ----

fn mk_rec(addr: u64, len: u14, cookie: u32) -> uN[128] {
    cookie ++ u18:0 ++ len ++ addr
}

// A gather record: bit 78 (MORE) says another segment follows.
fn mk_seg(addr: u64, len: u14, cookie: u32, more: u1) -> uN[128] {
    cookie ++ u17:0 ++ more ++ len ++ addr
}

fn with_csum(rec: uN[128], start: u8, off: u8) -> uN[128] {
    let rec = bit_slice_update(rec, u32:79, u1:1);
    let rec = bit_slice_update(rec, u32:80, start);
    bit_slice_update(rec, u32:88, off)
}

fn mk_sts(req_ok: u1, cmd_ok: u1, done_seq: u4, err_seen: u1,
          err_cause: u3) -> TxI {
    TxI {
        rec_v: u1:0, rec: uN[128]:0, gnt_v: u1:0,
        req_ok, cmd_ok, done_seq, err_seen, err_cause,
    }
}

fn run_ready(s: TxS, done_seq: u4) -> TxI {
    mk_sts(u1:1, u1:1, done_seq, u1:0, u3:0)
}

#[test]
fn test_clean_frame_flow() {
    // 300-byte frame at 0x1000: 3 ops (128, 128, 44). STREAM fires at
    // frame start, not with the last op.
    let s = tx_idle();
    let (s, o) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_rec(u64:0x1000, u14:300, u32:0xAB),
        ..run_ready(s, u4:0)
    });
    assert_eq(s.fsm, FSM_PHV);
    assert_eq(s.len, u14:300);

    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq(o.phv_v, u1:1);
    assert_eq(o.phv.len, u14:300);
    assert_eq(o.phv.ctag, u8:0);
    assert_eq(s.fsm, FSM_GNT);

    // gnt stall: no transition.
    let (s, _) = tx_step(s, TxI { gnt_v: u1:0, ..run_ready(s, u4:0) });
    assert_eq(s.fsm, FSM_GNT);
    let (s, _) = tx_step(s, TxI { gnt_v: u1:1, ..run_ready(s, u4:0) });
    assert_eq(s.fsm, FSM_RUN);

    // First activation in RUN: STREAM fires together with op 0.
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq(o.req_v, u1:1);
    assert_eq(o.req.addr, u64:0x1000);
    assert_eq(o.req.len, u8:128);
    assert_eq((o.cmd_v, o.cmd.kind, o.cmd.arg), (u1:1, CMD_STREAM, u14:300));
    assert_eq(s.cmds_sent, u4:1);
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq(o.req.addr, u64:0x1080);
    assert_eq(o.req.len, u8:128);
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq(o.req.addr, u64:0x1100);
    assert_eq(o.req.len, u8:44);
    assert_eq(s.issued_ops, u7:3);
    // Wait for stream retirement, then completion.
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req_v, o.cmd_v), (u1:0, u1:0));
    assert_eq(s.fsm, FSM_RUN);
    let (s, o) = tx_step(s, run_ready(s, u4:1));
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = tx_step(s, run_ready(s, u4:1));
    assert_eq(o.cpl_v, u1:1);
    // single record: the completion carries LAST
    assert_eq(o.cpl, cpl_record(u32:0xAB, u1:0, u3:0, u14:300,
                                u64:0x1000, u1:1));
    assert_eq(s.fsm, FSM_IDLE);
    assert_eq(s.ctag, u8:1);
}

#[test]
fn test_bad_descriptors() {
    // Zero length: completion with cause 4, nothing moved.
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_rec(u64:0x1000, u14:0, u32:7),
        ..run_ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err), (FSM_CPL, u1:1));
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq(o.cpl, cpl_record(u32:7, u1:1, CAUSE_REJECT, u14:0,
                                u64:0x1000, u1:1));
    assert_eq(s.fsm, FSM_IDLE);
    // Oversized length (> FRAME_MAX) is rejected.
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_rec(u64:0x1000, u14:9001, u32:8),
        ..run_ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err, s.cause), (FSM_CPL, u1:1, CAUSE_REJECT));
    let (s, _) = tx_step(s, run_ready(s, u4:0));
    // Non-zero checksum metadata without csum_en is rejected.
    let bad_csum = bit_slice_update(mk_rec(u64:0x1003, u14:100, u32:9),
                                    u32:80, u8:34);
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: bad_csum,
        ..run_ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err, s.cause), (FSM_CPL, u1:1, CAUSE_REJECT));
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq(o.cpl, cpl_record(u32:9, u1:1, CAUSE_REJECT, u14:0,
                                u64:0x1003, u1:1));
    assert_eq(s.fsm, FSM_IDLE);
}

#[test]
fn test_error_mid_frame_drains() {
    // 512B frame = 4 ops; error lands after 2 ops issued. STREAM already
    // fired at frame start, so the wrapper is draining via ERRBEAT.
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_rec(u64:0x2000, u14:512, u32:9),
        ..run_ready(s, u4:0)
    });
    let (s, _) = tx_step(s, run_ready(s, u4:0));  // PHV
    let (s, _) = tx_step(s, TxI { gnt_v: u1:1, ..run_ready(s, u4:0) });
    let (s, o) = tx_step(s, run_ready(s, u4:0));  // op 0 + STREAM
    let (s, o) = tx_step(s, run_ready(s, u4:0));  // op 1
    assert_eq(s.issued_ops, u7:2);
    assert_eq(s.streamed, u1:1);
    // Error seen: issue stops.
    let (s, o) = tx_step(s, TxI {
        err_seen: u1:1, err_cause: u3:2, ..run_ready(s, u4:0)
    });
    assert_eq(o.req_v, u1:0);
    assert_eq(s.err, u1:1);
    assert_eq(s.cause, u3:2);
    assert_eq(s.issued_ops, u7:2);
}

#[test]
fn test_error_after_stream_retires() {
    // 128B frame = 1 op; stream retires, then the err close arrives.
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_rec(u64:0x3000, u14:128, u32:5),
        ..run_ready(s, u4:0)
    });
    let (s, _) = tx_step(s, run_ready(s, u4:0));
    let (s, _) = tx_step(s, TxI { gnt_v: u1:1, ..run_ready(s, u4:0) });
    let (s, o) = tx_step(s, run_ready(s, u4:0));  // op 0 + STREAM
    assert_eq(o.cmd.kind, CMD_STREAM);
    // Stream retires with the err beat visible in the same status word:
    // the frame completes poisoned via the ERRBEAT/DISCARD path.
    let (s, _) = tx_step(s, TxI {
        done_seq: u4:1, err_seen: u1:1, err_cause: u3:3,
        ..run_ready(s, u4:1)
    });
    assert_eq(s.fsm, FSM_EBEAT);
    // ERRBEAT -> wait -> DISCARD{1 op} -> CPL -> DRAIN -> IDLE.
    let (s, o) = tx_step(s, run_ready(s, u4:1));
    assert_eq((o.cmd_v, o.cmd.kind), (u1:1, CMD_ERRBEAT));
    assert_eq(s.cmds_sent, u4:2);
    let (s, _) = tx_step(s, run_ready(s, u4:1));
    assert_eq(s.fsm, FSM_EBW);
    let (s, _) = tx_step(s, run_ready(s, u4:2));
    assert_eq(s.fsm, FSM_EDISC);
    let (s, o) = tx_step(s, run_ready(s, u4:2));
    assert_eq((o.cmd.kind, o.cmd.arg), (CMD_DISCARD, u14:1));
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = tx_step(s, run_ready(s, u4:3));
    assert_eq(o.cpl, cpl_record(u32:5, u1:1, u3:3, u14:128, u64:0x3000,
                                u1:1));
    assert_eq(s.fsm, FSM_DRAIN);
    let (s, _) = tx_step(s, run_ready(s, u4:3));
    assert_eq(s.fsm, FSM_IDLE);
    assert_eq(s.ctag, u8:1);
}

#[test]
fn test_issue_throttled_by_req_ok() {
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_rec(u64:0x0, u14:256, u32:0),
        ..run_ready(s, u4:0)
    });
    let (s, _) = tx_step(s, run_ready(s, u4:0));
    let (s, _) = tx_step(s, TxI { gnt_v: u1:1, ..run_ready(s, u4:0) });
    // req_ok low: no issue, no state change.
    let (s, o) = tx_step(s, TxI {
        req_ok: u1:0, ..run_ready(s, u4:0)
    });
    assert_eq((o.req_v, s.issued_b), (u1:0, u14:0));
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req_v, o.req.len), (u1:1, u8:128));
}

#[test]
fn test_max_frame_op_count() {
    // 9000B = 70 full 128B ops + one 40B tail = 71 ops.
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_rec(u64:0x0, u14:9000, u32:0),
        ..run_ready(s, u4:0)
    });
    let (s, _) = tx_step(s, run_ready(s, u4:0));
    let (s, _) = tx_step(s, TxI { gnt_v: u1:1, ..run_ready(s, u4:0) });
    let (s, o) = for (i, (s, o)) in u7:0..u7:70 {
        tx_step(s, run_ready(s, u4:0))
    }((s, tx_idle_out()));
    assert_eq(s.issued_b, u14:8960);
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req.len, s.issued_b, s.issued_ops),
              (u8:40, u14:9000, u7:71));
}

// ---- checksum-offload tests ----

#[test]
fn test_csum_single_segment_phv() {
    let s = tx_idle();
    let rec = with_csum(mk_rec(u64:0x1000, u14:100, u32:0x51),
                        u8:34, u8:16);
    let (s, _) = tx_step(s, TxI { rec_v: u1:1, rec, ..run_ready(s, u4:0) });
    assert_eq((s.fsm, s.csum_en, s.csum_start, s.csum_off),
              (FSM_PHV, u1:1, u8:34, u8:16));
    let (_, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.phv.csum_en, o.phv.csum_start, o.phv.csum_off,
               o.phv.len),
              (u1:1, u8:34, u8:16, u14:100));
}

#[test]
fn test_csum_gather_checked_at_final_segment() {
    let s = tx_idle();
    let rec0 = with_csum(mk_seg(u64:0x1000, u14:100, u32:0x61, u1:1),
                         u8:80, u8:16);
    let (s, _) = tx_step(s, TxI { rec_v: u1:1, rec: rec0,
                                  ..run_ready(s, u4:0) });
    assert_eq((s.fsm, s.err), (FSM_SEG, u1:0));
    // 100 < 80 + 16 + 2, but this is not the final segment: no reject yet.
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_seg(u64:0x2000, u14:100, u32:0x62, u1:0),
        ..run_ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err, s.len), (FSM_PHV, u1:0, u14:200));
    let (_, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.phv.csum_en, o.phv.csum_start, o.phv.csum_off),
              (u1:1, u8:80, u8:16));
}

#[test]
fn test_csum_out_of_bounds_rejected() {
    let s = tx_idle();
    let rec = with_csum(mk_rec(u64:0x1000, u14:60, u32:0x71),
                        u8:50, u8:16);
    let (s, _) = tx_step(s, TxI { rec_v: u1:1, rec, ..run_ready(s, u4:0) });
    assert_eq((s.fsm, s.err, s.cause), (FSM_CPL, u1:1, CAUSE_REJECT));
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq(o.cpl, cpl_record(u32:0x71, u1:1, CAUSE_REJECT, u14:0,
                                u64:0x1000, u1:1));
    assert_eq(s.fsm, FSM_IDLE);
}

#[test]
fn test_csum_gather_out_of_bounds_rejected() {
    let s = tx_idle();
    let rec0 = with_csum(mk_seg(u64:0x1000, u14:60, u32:0x81, u1:1),
                         u8:100, u8:16);
    let (s, _) = tx_step(s, TxI { rec_v: u1:1, rec: rec0,
                                  ..run_ready(s, u4:0) });
    assert_eq((s.fsm, s.err), (FSM_SEG, u1:0));
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_seg(u64:0x2000, u14:40, u32:0x82, u1:0),
        ..run_ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err, s.cause), (FSM_CPL, u1:1, CAUSE_REJECT));
}

// ---- gather tests ----

#[test]
fn test_gather_two_segments() {
    // 256B frame as two 128B segments at 0x1000 / 0x2000; the frame total
    // is the sum of the segment lengths.
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_seg(u64:0x1000, u14:128, u32:0xA1, u1:1),
        ..run_ready(s, u4:0)
    });
    assert_eq(s.fsm, FSM_SEG);
    assert_eq(s.nseg, u4:1);
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_seg(u64:0x2000, u14:128, u32:0xA2, u1:0),
        ..run_ready(s, u4:0)
    });
    assert_eq(s.fsm, FSM_PHV);
    assert_eq(s.nseg, u4:2);
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.phv_v, o.phv.len), (u1:1, u14:256));
    let (s, _) = tx_step(s, TxI { gnt_v: u1:1, ..run_ready(s, u4:0) });
    assert_eq(s.fsm, FSM_RUN);
    // op 0 from segment 0 (+STREAM)
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req.addr, o.req.len), (u64:0x1000, u8:128));
    assert_eq((o.cmd_v, o.cmd.arg), (u1:1, u14:256));
    // segment 0 exhausted: next op must come from segment 1
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req.addr, o.req.len), (u64:0x2000, u8:128));
    assert_eq(s.issued_b, u14:256);
    // stream retires -> two completions, LAST only on the second
    let (s, _) = tx_step(s, run_ready(s, u4:1));
    assert_eq(s.fsm, FSM_CPL);
    // each completion carries its own segment's length and address
    let (s, o) = tx_step(s, run_ready(s, u4:1));
    assert_eq(o.cpl, cpl_record(u32:0xA1, u1:0, u3:0, u14:128,
                                u64:0x1000, u1:0));
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = tx_step(s, run_ready(s, u4:1));
    assert_eq(o.cpl, cpl_record(u32:0xA2, u1:0, u3:0, u14:128,
                                u64:0x2000, u1:1));
    assert_eq(s.fsm, FSM_IDLE);
}

#[test]
fn test_gather_ops_never_straddle_a_segment() {
    // 192B total as 100B + 92B: ops are 100 then 92, not 128 + 64.
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_seg(u64:0x4000, u14:100, u32:1, u1:1),
        ..run_ready(s, u4:0)
    });
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_seg(u64:0x5000, u14:92, u32:2, u1:0),
        ..run_ready(s, u4:0)
    });
    assert_eq(s.fsm, FSM_PHV);
    let (s, _) = tx_step(s, run_ready(s, u4:0));
    let (s, _) = tx_step(s, TxI { gnt_v: u1:1, ..run_ready(s, u4:0) });
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req.addr, o.req.len), (u64:0x4000, u8:100));
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req.addr, o.req.len), (u64:0x5000, u8:92));
    assert_eq(s.issued_b, u14:192);
}

#[test]
fn test_gather_total_over_cap_rejected() {
    // 8 x 1200B = 9600B > FRAME_MAX: reject, and still emit one
    // completion per record consumed.
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_seg(u64:0x1000, u14:1200, u32:0, u1:1),
        ..run_ready(s, u4:0)
    });
    let (s, _) = for (i, (s, _)) in u32:0..u32:7 {
        let more = if i == u32:6 { u1:0 } else { u1:1 };
        tx_step(s, TxI {
            rec_v: u1:1,
            rec: mk_seg(u64:0x2000 + (i as u64) * u64:0x1000, u14:1200,
                        i as u32 + u32:1, more),
            ..run_ready(s, u4:0)
        })
    }((s, tx_idle_out()));
    assert_eq((s.fsm, s.err, s.cause), (FSM_CPL, u1:1, CAUSE_REJECT));
    assert_eq(s.nseg, u4:8);
    // one completion per record, LAST only on the final one
    let (s, _) = for (i, (s, _)) in u32:0..u32:8 {
        tx_step(s, run_ready(s, u4:0))
    }((s, tx_idle_out()));
    assert_eq(s.fsm, FSM_IDLE);
}

#[test]
fn test_unaligned_single_segment() {
    // 300B frame at 0x1003: first op trims to the 128B boundary (125B),
    // then aligned 128B, then 47B tail.
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_rec(u64:0x1003, u14:300, u32:0xC1),
        ..run_ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err, s.len), (FSM_PHV, u1:0, u14:300));
    let (s, _) = tx_step(s, run_ready(s, u4:0));
    let (s, _) = tx_step(s, TxI { gnt_v: u1:1, ..run_ready(s, u4:0) });
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req_v, o.req.addr, o.req.len), (u1:1, u64:0x1003, u8:125));
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req_v, o.req.addr, o.req.len), (u1:1, u64:0x1080, u8:128));
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req_v, o.req.addr, o.req.len), (u1:1, u64:0x1100, u8:47));
    assert_eq((s.issued_b, s.issued_ops), (u14:300, u7:3));
    let (s, _) = tx_step(s, run_ready(s, u4:1));
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = tx_step(s, run_ready(s, u4:1));
    assert_eq(o.cpl, cpl_record(u32:0xC1, u1:0, u3:0, u14:300,
                                u64:0x1003, u1:1));
    assert_eq(s.fsm, FSM_IDLE);
}

#[test]
fn test_unaligned_4k_boundary_split() {
    // 64B segment at 0x1FF0 crosses the 4 KiB boundary at 0x2000: slicing
    // to 128B boundaries splits it into 0x1FF0 (16B) and 0x2000 (48B).
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_rec(u64:0x1FF0, u14:64, u32:0xC2),
        ..run_ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err), (FSM_PHV, u1:0));
    let (s, _) = tx_step(s, run_ready(s, u4:0));
    let (s, _) = tx_step(s, TxI { gnt_v: u1:1, ..run_ready(s, u4:0) });
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req_v, o.req.addr, o.req.len), (u1:1, u64:0x1FF0, u8:16));
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req_v, o.req.addr, o.req.len), (u1:1, u64:0x2000, u8:48));
    assert_eq((s.issued_b, s.issued_ops), (u14:64, u7:2));
}

#[test]
fn test_unaligned_gather_two_segments() {
    // 66B at 0x1002 + 1448B at 0x207E = 1514B:
    //   seg 0: 0x1002 len 66 (fits within 128B boundary)
    //   seg 1: 0x207E len 2, 11x 128B (0x2080..0x2580), 0x2600 len 38
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_seg(u64:0x1002, u14:66, u32:0xD1, u1:1),
        ..run_ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err), (FSM_SEG, u1:0));
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_seg(u64:0x207E, u14:1448, u32:0xD2, u1:0),
        ..run_ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err, s.len, s.nseg), (FSM_PHV, u1:0, u14:1514, u4:2));
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.phv_v, o.phv.len), (u1:1, u14:1514));
    let (s, _) = tx_step(s, TxI { gnt_v: u1:1, ..run_ready(s, u4:0) });
    // op 0: seg 0
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req.addr, o.req.len), (u64:0x1002, u8:66));
    // op 1: seg 1 prefix to 128B boundary
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req.addr, o.req.len), (u64:0x207E, u8:2));
    // ops 2..12: eleven 128B-aligned interior ops
    let (s, _) = for (k, (s, _)) in u32:0..u32:11 {
        let (ns, o) = tx_step(s, run_ready(s, u4:0));
        assert_eq((o.req.addr, o.req.len),
                  (u64:0x2080 + (k as u64) * u64:128, u8:128));
        (ns, o)
    }((s, tx_idle_out()));
    // op 13: seg 1 tail
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req.addr, o.req.len), (u64:0x2600, u8:38));
    assert_eq((s.issued_b, s.issued_ops), (u14:1514, u7:14));
    // completions carry each segment's original unaligned addr & len
    let (s, _) = tx_step(s, run_ready(s, u4:1));
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = tx_step(s, run_ready(s, u4:1));
    assert_eq(o.cpl, cpl_record(u32:0xD1, u1:0, u3:0, u14:66,
                                u64:0x1002, u1:0));
    let (s, o) = tx_step(s, run_ready(s, u4:1));
    assert_eq(o.cpl, cpl_record(u32:0xD2, u1:0, u3:0, u14:1448,
                                u64:0x207E, u1:1));
    assert_eq(s.fsm, FSM_IDLE);
}

#[test]
fn test_worst_case_8seg_9000b_unaligned_ops() {
    // Worst-case op count for 8 segments totaling 9000B:
    //   7 segments of 2B at offset 127 (each 1B + 1B = 2 ops -> 14 ops, 14B)
    //   1 segment of 8986B at offset 127 (1B + 70*128B + 25B = 72 ops)
    // Total = 86 ops (<= 127, no u7 wrap).
    let s = tx_idle();
    let (s, _) = for (i, (s, _)) in u32:0..u32:7 {
        tx_step(s, TxI {
            rec_v: u1:1,
            rec: mk_seg(u64:0x107F + (i as u64) * u64:0x1000, u14:2,
                        i as u32, u1:1),
            ..run_ready(s, u4:0)
        })
    }((s, tx_idle_out()));
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1,
        rec: mk_seg(u64:0x807F, u14:8986, u32:7, u1:0),
        ..run_ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err, s.len, s.nseg), (FSM_PHV, u1:0, u14:9000, u4:8));
    let (s, _) = tx_step(s, run_ready(s, u4:0));
    let (s, _) = tx_step(s, TxI { gnt_v: u1:1, ..run_ready(s, u4:0) });
    let (s, o) = for (k, (s, _)) in u32:0..u32:86 {
        let (ns, o) = tx_step(s, run_ready(s, u4:0));
        assert_eq(o.req_v, u1:1);
        (ns, o)
    }((s, tx_idle_out()));
    assert_eq((o.req.addr, o.req.len), (u64:0xA380, u8:25));
    assert_eq((s.issued_b, s.issued_ops), (u14:9000, u7:86));
    // Next activation issues no more ops.
    let (s, o) = tx_step(s, run_ready(s, u4:0));
    assert_eq((o.req_v, s.issued_ops), (u1:0, u7:86));
}

#[test]
fn test_gather_table_full_rejected() {
    // A ninth segment cannot be taken: reject instead of overflowing.
    let s = tx_idle();
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_seg(u64:0x1000, u14:128, u32:0, u1:1),
        ..run_ready(s, u4:0)
    });
    let (s, _) = for (i, (s, _)) in u32:0..u32:7 {
        tx_step(s, TxI {
            rec_v: u1:1,
            rec: mk_seg(u64:0x2000 + (i as u64) * u64:0x100, u14:128,
                        i as u32 + u32:1, u1:1),
            ..run_ready(s, u4:0)
        })
    }((s, tx_idle_out()));
    assert_eq(s.nseg, u4:8);
    // a ninth record cannot be taken
    let (s, _) = tx_step(s, TxI {
        rec_v: u1:1, rec: mk_seg(u64:0x9000, u14:128, u32:99, u1:1),
        ..run_ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err), (FSM_CPL, u1:1));
    assert_eq(s.nseg, u4:8);
}
