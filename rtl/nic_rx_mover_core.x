// nic_rx_mover_core.x — RX data mover control core (DSLX).
//
// Frame flow: take an ibuf frame header (phv {ctag, len}), then as many
// SQ1 free-buffer records as the frame needs (scatter: each record's len
// is that buffer's capacity, 0 meaning "the whole frame" for the legacy
// one-buffer-per-frame driver), stream the frame out of ibuf (one block
// read per 128B), post window beats on the dma-engine write port
// (relax=1, up to 1024B per op sliced to 1 KiB boundaries), wait until
// all write data beats have streamed (so frm_csum is latched), and push
// completions into the wrapper's BRESP-gated pending completion FIFO
// (posted-write ordering gives flag-after-data without an inter-frame
// BRESP bubble). One completion per record consumed, so the SQ ring's
// credits stay balanced; the final buffer of a frame carries LAST (bit
// 95 of the completion record).
//
// This core owns only narrow control state: the frame/buffer pairing,
// the op issue loop (<=1024B ops never crossing 1 KiB or buffer
// boundaries), and the completion record. The wrapper (nic_rx_mover_wb.v)
// owns the data plane: the ibuf block-request loop, the rdat word FIFO,
// the BUF_BYTES->BEAT_BYTES packer, byte-enable generation, the
// misaligned-buffer discard drain, and the decoupled BRESP completion gate.
//
// Core -> wrapper commands (one u25 channel, first field at MSB):
//   FRAME{discard, ctag, len}: start a frame; discard=1 drains and drops
//     (arg = {discard[22], ctag[21:14], len[13:0]});
//     (misaligned buffer), discard=0 streams to the engine.
//   OP{len}:                   stream <len> bytes (1..1024) as one write
//     op (the matching wr_req travels the core->wrapper req skid; the
//     wrapper releases the op's beats only after the engine accepts the
//     req).
//   MALIGN:                    set the sticky misalign output.
// Wrapper -> core is one always-valid status word (staleness-safe):
//   sts = {done_seq[5:2], cmd_ok[1], req_ok[0]}
// done_seq is a monotonically increasing count of retired wrapper
// commands (sequence numbers are safe under pipeline-stale sampling;
// levels are not).

import std;

// ---- constants ----
const OP_BYTES = u14:1024;           // max write op length (<= 1 KiB boundary)
const FRAME_MAX = u14:9000;

const MAX_SEG = u4:8;                // buffers per frame (table depth)

const FSM_IDLE = u4:0;
const FSM_BUF = u4:1;                // taking free buffers for this frame
const FSM_FRAME = u4:2;
const FSM_OPS = u4:3;
const FSM_DATA_WAIT = u4:4;          // wait for wr_dat stream to finish
const FSM_DISC_WAIT = u4:5;
const FSM_CPL = u4:6;

const CMD_FRAME = u2:0;
const CMD_OP = u2:1;
const CMD_MALIGN = u2:2;

const CAUSE_REJECT = u3:4;           // buffer rejected (misaligned)

// ---- channel payload structs (XLS packs the FIRST field at the MSB) ----
struct Req { len: u11, addr: u64 }
struct Cmd { kind: u2, arg: uN[23] }

struct RxS {
    fsm: u4,
    len: u14,                        // frame length (from phv)
    ctag: u8,
    issued_b: u14,                   // payload bytes issued
    cmds_sent: u4,
    err: u1,
    cause: u3,
    // scatter: one frame = up to MAX_SEG buffers
    nbuf: u4,
    cur: u4,                         // buffer being written
    buf_off: u14,                    // bytes written into the current buffer
    cpl_idx: u4,                     // next completion to emit
    covered: u14,                    // frame bytes the taken buffers cover
    // Packed vectors, not unpacked arrays: XLS emits whole-array
    // assignments for the latter and icarus cannot elaborate those. DSLX
    // has no dynamic bit slices either, so access goes through the
    // mux-chain helpers below.
    buf_addr: uN[512],
    buf_cookie: uN[256],
    buf_written: uN[112],
}

struct RxI {
    phv_v: u1,
    phv: uN[22],                     // {len[21:8], ctag[7:0]}
    rec_v: u1,
    rec: uN[128],                    // {cookie, rsvd, len, addr}
    req_ok: u1,
    cmd_ok: u1,
    done_seq: u4,
}

struct RxO {
    req_v: u1,
    req: Req,
    cmd_v: u1,
    cmd: Cmd,
    cpl_v: u1,
    cpl: uN[128],
}

fn rx_idle() -> RxS {
    RxS {
        fsm: FSM_IDLE, len: u14:0, ctag: u8:0,
        issued_b: u14:0, cmds_sent: u4:0,
        err: u1:0, cause: u3:0,
        nbuf: u4:0, cur: u4:0, buf_off: u14:0, cpl_idx: u4:0, covered: u14:0,
        buf_addr: uN[512]:0,
        buf_cookie: uN[256]:0,
        buf_written: uN[112]:0,
    }
}

fn rx_idle_out() -> RxO {
    RxO {
        req_v: u1:0, req: Req { len: u11:0, addr: u64:0 },
        cmd_v: u1:0, cmd: Cmd { kind: CMD_FRAME, arg: uN[23]:0 },
        cpl_v: u1:0, cpl: uN[128]:0,
    }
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

// `last` is bit 95 of the completion record: the legacy one-buffer-per-
// frame driver always sees it set and simply ignores the bit.
fn cpl_record(cookie: u32, err: u1, cause: u3, len: u14, addr: u64,
               last: u1) -> uN[128] {
    cookie ++ last ++ err ++ u11:0 ++ cause ++ u2:0 ++ len ++ addr
}

// Pure one-activation transition (same discipline as the TX core:
// rec/phv/cpl are blocking channel ops in the proc; req/cmd are
// margin-accounted send_if offers).
fn rx_step(s: RxS, i: RxI) -> (RxS, RxO) {
    let o0 = rx_idle_out();

    if s.fsm == FSM_IDLE {
        // The frame header comes first; buffers are taken after it, so the
        // core knows how many it needs. cmds_sent is intentionally carried
        // across frames to stay synchronized with wrapper done_seq.
        if i.phv_v == u1:1 {
            (RxS {
                 fsm: FSM_BUF,
                 len: i.phv[8:22],
                 ctag: i.phv[0:8],
                 issued_b: u14:0,
                 err: u1:0, cause: u3:0,
                 nbuf: u4:0, cur: u4:0, buf_off: u14:0, cpl_idx: u4:0,
                 covered: u14:0,
                 ..s
             }, o0)
        } else {
            (s, o0)
        }
    } else if s.fsm == FSM_BUF {
        // Take free buffers until they cover the frame. A record's len is
        // that buffer's capacity; 0 means "big enough for any frame", which
        // is what the legacy one-buffer-per-frame driver posts.
        if i.rec_v == u1:1 {
            let raddr = i.rec[0:64];
            let rlen = i.rec[64:78];
            let rcookie = i.rec[96:128];
            let bad = (raddr[0:7] != u7:0 || i.rec[78:96] != u18:0) as u1;
            let cap = if rlen == u14:0 { FRAME_MAX } else { rlen };
            let rem = s.len - s.covered;
            let w = if cap < rem { cap } else { rem };
            // A ninth buffer cannot be taken while the frame still needs
            // one: reject instead of writing out of bounds.
            let full = s.nbuf == MAX_SEG;
            let bad1 = (bad | (full & (rem != u14:0))) as u1;
            let idx = if full { u4:0 } else { s.nbuf };
            let addrs = if full { s.buf_addr }
                        else { wr64(s.buf_addr, idx, raddr) };
            let cookies = if full { s.buf_cookie }
                          else { wr32(s.buf_cookie, idx, rcookie) };
            let writ = if full { s.buf_written }
                       else { wr14(s.buf_written, idx, w) };
            let nbuf = if full { s.nbuf } else { s.nbuf + u4:1 };
            let covered = if full { s.covered } else { s.covered + w };
            let done = (covered >= s.len) || bad1 == u1:1;
            (RxS {
                 err: (s.err | bad1) as u1,
                 cause: if bad1 == u1:1 { CAUSE_REJECT } else { s.cause },
                 nbuf, covered,
                 buf_addr: addrs, buf_cookie: cookies, buf_written: writ,
                 fsm: if done { FSM_FRAME } else { FSM_BUF },
                 ..s
             }, o0)
        } else {
            (s, o0)
        }
    } else if s.fsm == FSM_FRAME {
        // FRAME command (+ the wrapper drops the frame when discard is set).
        if i.cmd_ok == u1:1 {
            (RxS {
                 fsm: if s.err == u1:1 { FSM_DISC_WAIT } else { FSM_OPS },
                 cmds_sent: s.cmds_sent + u4:1,
                 ..s
             },
             RxO { cmd_v: u1:1,
                   cmd: Cmd { kind: CMD_FRAME,
                              arg: s.err ++ s.ctag ++ s.len },
                   ..o0 })
        } else {
            (s, o0)
        }
    } else if s.fsm == FSM_OPS {
        // Op loop: one wr_req + one OP command per <=1024B slice, never
        // crossing a 1 KiB (or 4 KiB) boundary or a buffer boundary.
        let cur_len = rd14(s.buf_written, s.cur);
        let buf_rem = cur_len - s.buf_off;
        let cur_addr = rd64(s.buf_addr, s.cur) + s.buf_off as u64;
        let room1k = u11:1024 - (cur_addr[0:10] as u11);
        let issuing = s.issued_b < s.len && buf_rem != u14:0 &&
                      i.req_ok == u1:1 && i.cmd_ok == u1:1;
        let oplen = if buf_rem >= (room1k as u14) { room1k }
                    else { buf_rem[0:11] };
        let issued_b = if issuing { s.issued_b + oplen as u14 }
                       else { s.issued_b };
        let buf_off = if issuing { s.buf_off + oplen as u14 }
                      else { s.buf_off };
        let buf_done = buf_off == cur_len;
        let cur = if buf_done && (s.cur + u4:1) < s.nbuf { s.cur + u4:1 }
                  else { s.cur };
        let buf_off_n = if buf_done { u14:0 } else { buf_off };
        (RxS {
             fsm: if issued_b == s.len { FSM_DATA_WAIT } else { FSM_OPS },
             issued_b, cur, buf_off: buf_off_n,
             cmds_sent: if issuing { s.cmds_sent + u4:1 } else { s.cmds_sent },
             ..s
         },
         RxO {
             req_v: issuing as u1,
             req: Req { len: oplen, addr: cur_addr },
             cmd_v: issuing as u1,
             cmd: Cmd { kind: CMD_OP, arg: oplen as uN[23] },
             ..o0
         })
    } else if s.fsm == FSM_DATA_WAIT {
        // Wait until the wrapper retires the final OP command (all wr_dat
        // beats streamed into axi_dma_engine and frm_csum latched), then
        // hand completions to the wrapper's BRESP-gated FIFO and move on
        // to the next frame without waiting for AXI BRESPs.
        if i.done_seq == s.cmds_sent {
            (RxS { fsm: FSM_CPL, ..s }, o0)
        } else {
            (s, o0)
        }
    } else if s.fsm == FSM_DISC_WAIT {
        // Discard drain: the wrapper retires the FRAME command when the
        // whole frame has been read out of ibuf and dropped.
        if i.done_seq == s.cmds_sent {
            (RxS { fsm: FSM_CPL, ..s }, o0)
        } else {
            (s, o0)
        }
    } else if s.fsm == FSM_CPL {
        // One completion per record consumed, LAST on the final buffer.
        let idx = s.cpl_idx;
        let last = (idx + u4:1 == s.nbuf) as u1;
        (RxS {
             cpl_idx: idx + u4:1,
             fsm: if last == u1:1 { FSM_IDLE } else { FSM_CPL },
             ..s
         },
         RxO { cpl_v: u1:1,
               cpl: cpl_record(rd32(s.buf_cookie, idx), s.err, s.cause,
                               rd14(s.buf_written, idx),
                               rd64(s.buf_addr, idx), last), ..o0 })
    } else {
        (rx_idle(), o0)
    }
}

// ---- proc: thin channel mapping over rx_step ----

proc RxCore {
    phv_r: chan<uN[22]> in;
    rec_r: chan<uN[128]> in;
    sts_r: chan<u16> in;
    req_s: chan<Req> out;
    cmd_s: chan<Cmd> out;
    cpl_s: chan<uN[128]> out;

    config(phv_r: chan<uN[22]> in, rec_r: chan<uN[128]> in,
           sts_r: chan<u16> in,
           req_s: chan<Req> out, cmd_s: chan<Cmd> out,
           cpl_s: chan<uN[128]> out) {
        (phv_r, rec_r, sts_r, req_s, cmd_s, cpl_s)
    }

    init { rx_idle() }

    next(s: RxS) {
        let tok = join();
        // Always-valid wrapper status (blocking recv is exact: the
        // wrapper drives it every cycle).
        let (tok, sts) = recv(tok, sts_r);
        // The frame header and the free buffers are independent channels:
        // a scatter frame takes several buffers after one header.
        let (tok, phv, phv_v) = recv_if_non_blocking(
            tok, phv_r, s.fsm == FSM_IDLE, uN[22]:0);
        let (tok, rec, rec_v) = recv_if_non_blocking(
            tok, rec_r, s.fsm == FSM_BUF, uN[128]:0);
        let i = RxI {
            phv_v, phv, rec_v, rec,
            req_ok: sts[0:1],
            cmd_ok: sts[1:2],
            done_seq: sts[2:6],
        };
        let (ns, o) = rx_step(s, i);
        let tok = send_if(tok, req_s, o.req_v == u1:1, o.req);
        let tok = send_if(tok, cmd_s, o.cmd_v == u1:1, o.cmd);
        let tok = send_if(tok, cpl_s, o.cpl_v == u1:1, o.cpl);
        ns
    }
}

// ---- tests ----

fn mk_phv(ctag: u8, len: u14) -> uN[22] {
    len ++ ctag
}

// A free-buffer record: {cookie, rsvd, len (capacity, 0 = any frame), addr}
fn mk_rec(addr: u64, cap: u14, cookie: u32) -> uN[128] {
    cookie ++ u18:0 ++ cap ++ addr
}

fn mk_sts(req_ok: u1, cmd_ok: u1, done_seq: u4) -> RxI {
    RxI {
        phv_v: u1:0, phv: uN[22]:0,
        rec_v: u1:0, rec: uN[128]:0,
        req_ok, cmd_ok, done_seq,
    }
}

fn ready(s: RxS, done_seq: u4) -> RxI {
    mk_sts(u1:1, u1:1, done_seq)
}

// helper: one step with all sinks ready
fn rxr_step(s: RxS, done_seq: u4) -> (RxS, RxO) {
    rx_step(s, ready(s, done_seq))
}

// take the frame header, then one legacy buffer (cap 0 = any frame)
fn start_legacy_from(s: RxS, addr: u64, cookie: u32, ctag: u8, len: u14,
                     done_seq: u4) -> RxS {
    let (s, _) = rx_step(s, RxI {
        phv_v: u1:1, phv: mk_phv(ctag, len), ..ready(s, done_seq)
    });
    let (s, _) = rx_step(s, RxI {
        rec_v: u1:1, rec: mk_rec(addr, u14:0, cookie), ..ready(s, done_seq)
    });
    s
}

fn start_legacy(addr: u64, cookie: u32, ctag: u8, len: u14) -> RxS {
    start_legacy_from(rx_idle(), addr, cookie, ctag, len, u4:0)
}

#[test]
fn test_clean_frame_flow_1514() {
    // 1514B frame into one 1K-aligned buffer at 0x40000: ops 1024 + 490.
    let s = start_legacy(u64:0x40000, u32:0x5A, u8:3, u14:1514);
    assert_eq(s.fsm, FSM_FRAME);
    assert_eq((s.len, s.nbuf, s.covered), (u14:1514, u4:1, u14:1514));

    // FRAME command.
    let (s, o) = rxr_step(s, u4:0);
    assert_eq((o.cmd_v, o.cmd.kind), (u1:1, CMD_FRAME));
    assert_eq(o.cmd.arg, (u1:0 ++ u8:3 ++ u14:1514) as uN[23]);
    assert_eq((s.fsm, s.cmds_sent), (FSM_OPS, u4:1));

    // Op loop: 1024B then 490B.
    let (s, o) = rxr_step(s, u4:1);
    assert_eq((o.req_v, o.req.len, o.req.addr), (u1:1, u11:1024, u64:0x40000));
    assert_eq((o.cmd.kind, o.cmd.arg), (CMD_OP, uN[23]:1024));
    assert_eq(s.cmds_sent, u4:2);
    let (s, o) = rxr_step(s, u4:1);
    assert_eq((o.req_v, o.req.len, o.req.addr), (u1:1, u11:490, u64:0x40400));
    assert_eq((o.cmd.kind, o.cmd.arg), (CMD_OP, uN[23]:490));
    assert_eq((s.fsm, s.cmds_sent), (FSM_DATA_WAIT, u4:3));

    // Wait for done_seq == cmds_sent (3), then emit completion immediately.
    let (s, _) = rxr_step(s, u4:2);
    assert_eq(s.fsm, FSM_DATA_WAIT);
    let (s, _) = rxr_step(s, u4:3);
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = rxr_step(s, u4:3);
    assert_eq(o.cpl_v, u1:1);
    assert_eq(o.cpl, cpl_record(u32:0x5A, u1:0, u3:0, u14:1514,
                                u64:0x40000, u1:1));
    assert_eq((s.fsm, s.cmds_sent), (FSM_IDLE, u4:3));
}

#[test]
fn test_jumbo_frame_9000_slicing() {
    // 9000B frame at 0x40000: 8 x 1024B + 808B = 9 ops.
    let s = start_legacy(u64:0x40000, u32:0x99, u8:5, u14:9000);
    let (s, _) = rxr_step(s, u4:0);     // FRAME (cmds_sent = 1)
    let (s, _) = for (i, (s, _)) in u32:0..u32:8 {
        let (ns, o) = rxr_step(s, u4:1);
        assert_eq((o.req_v, o.req.len), (u1:1, u11:1024));
        assert_eq(o.req.addr, u64:0x40000 + (i as u64) * u64:1024);
        (ns, o)
    }((s, rx_idle_out()));
    let (s, o) = rxr_step(s, u4:1);
    assert_eq((o.req_v, o.req.len, o.req.addr), (u1:1, u11:808, u64:0x42000));
    assert_eq((s.fsm, s.issued_b, s.cmds_sent), (FSM_DATA_WAIT, u14:9000, u4:10));
    let (s, _) = rxr_step(s, u4:10);
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = rxr_step(s, u4:10);
    assert_eq(o.cpl, cpl_record(u32:0x99, u1:0, u3:0, u14:9000,
                                u64:0x40000, u1:1));
    assert_eq(s.fsm, FSM_IDLE);
}

#[test]
fn test_non_1k_aligned_buffer_never_crosses_1k_or_4k() {
    // 128B-aligned non-1K-aligned buffer at 0x0F80, len 300:
    // op 0: 0x0F80 len 128 (stops at 0x1000, never crosses 4K!)
    // op 1: 0x1000 len 172
    let s = start_legacy(u64:0x0F80, u32:0x42, u8:4, u14:300);
    let (s, _) = rxr_step(s, u4:0);     // FRAME
    let (s, o) = rxr_step(s, u4:1);
    assert_eq((o.req_v, o.req.addr, o.req.len), (u1:1, u64:0x0F80, u11:128));
    assert_eq((o.cmd.kind, o.cmd.arg), (CMD_OP, uN[23]:128));
    let (s, o) = rxr_step(s, u4:1);
    assert_eq((o.req_v, o.req.addr, o.req.len), (u1:1, u64:0x1000, u11:172));
    assert_eq((o.cmd.kind, o.cmd.arg), (CMD_OP, uN[23]:172));
    assert_eq((s.fsm, s.issued_b), (FSM_DATA_WAIT, u14:300));
}

#[test]
fn test_cmds_sent_carryover_across_frames_and_discard() {
    // Frame 1: normal 1514B frame (FRAME + 2 ops -> cmds_sent = 3).
    let s = start_legacy(u64:0x40000, u32:1, u8:1, u14:1514);
    let (s, _) = rxr_step(s, u4:0);     // FRAME -> cmds_sent=1
    let (s, _) = rxr_step(s, u4:1);     // op 0  -> cmds_sent=2
    let (s, _) = rxr_step(s, u4:2);     // op 1  -> cmds_sent=3
    let (s, _) = rxr_step(s, u4:3);     // DATA_WAIT -> CPL
    let (s, _) = rxr_step(s, u4:3);     // CPL -> IDLE (cmds_sent stays 3!)
    assert_eq((s.fsm, s.cmds_sent), (FSM_IDLE, u4:3));

    // Frame 2: misaligned discard frame (FRAME -> cmds_sent = 4).
    let s = start_legacy_from(s, u64:0x40004, u32:2, u8:2, u14:100, u4:3);
    assert_eq((s.fsm, s.err, s.cause, s.cmds_sent),
              (FSM_FRAME, u1:1, CAUSE_REJECT, u4:3));
    let (s, o) = rxr_step(s, u4:3);     // FRAME(discard=1) -> cmds_sent=4
    assert_eq(o.cmd.arg[22:23], u1:1);
    assert_eq((s.fsm, s.cmds_sent), (FSM_DISC_WAIT, u4:4));
    // Must stay in DISC_WAIT while done_seq is still 3, exit at 4.
    let (s, _) = rxr_step(s, u4:3);
    assert_eq(s.fsm, FSM_DISC_WAIT);
    let (s, _) = rxr_step(s, u4:4);
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = rxr_step(s, u4:4);
    assert_eq(o.cpl, cpl_record(u32:2, u1:1, CAUSE_REJECT, u14:100,
                                u64:0x40004, u1:1));
    assert_eq((s.fsm, s.cmds_sent), (FSM_IDLE, u4:4));

    // Frame 3: normal 200B frame (FRAME + 1 op -> cmds_sent = 6).
    let s = start_legacy_from(s, u64:0x50000, u32:3, u8:3, u14:200, u4:4);
    let (s, _) = rxr_step(s, u4:4);     // FRAME -> cmds_sent=5
    let (s, o) = rxr_step(s, u4:5);     // op 0  -> cmds_sent=6
    assert_eq((o.req.addr, o.req.len), (u64:0x50000, u11:200));
    assert_eq((s.fsm, s.cmds_sent), (FSM_DATA_WAIT, u4:6));
    let (s, _) = rxr_step(s, u4:5);
    assert_eq(s.fsm, FSM_DATA_WAIT);
    let (s, _) = rxr_step(s, u4:6);
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = rxr_step(s, u4:6);
    assert_eq(o.cpl, cpl_record(u32:3, u1:0, u3:0, u14:200,
                                u64:0x50000, u1:1));
    assert_eq((s.fsm, s.cmds_sent), (FSM_IDLE, u4:6));
}

#[test]
fn test_misaligned_buffer_discards() {
    let s = start_legacy(u64:0x40004, u32:7, u8:1, u14:100);
    assert_eq((s.fsm, s.err, s.cause), (FSM_FRAME, u1:1, CAUSE_REJECT));
    // FRAME with discard set; no ops are ever issued.
    let (s, o) = rxr_step(s, u4:0);
    assert_eq(o.cmd.arg[22:23], u1:1);
    assert_eq(s.fsm, FSM_DISC_WAIT);
    // Drain completes (wrapper retires the FRAME command).
    let (s, _) = rxr_step(s, u4:0);
    assert_eq(s.fsm, FSM_DISC_WAIT);
    let (s, _) = rxr_step(s, u4:1);
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = rxr_step(s, u4:1);
    assert_eq(o.cpl, cpl_record(u32:7, u1:1, CAUSE_REJECT, u14:100,
                                u64:0x40004, u1:1));
    assert_eq(s.fsm, FSM_IDLE);
}

#[test]
fn test_issue_throttled_by_sink_status() {
    let s = start_legacy(u64:0x40000, u32:1, u8:0, u14:1500);
    let (s, _) = rxr_step(s, u4:0);   // FRAME
    // req_ok low: no issue, no state change.
    let (s, o) = rx_step(s, RxI { req_ok: u1:0, ..ready(s, u4:1) });
    assert_eq((o.req_v, s.issued_b), (u1:0, u14:0));
    let (s, o) = rxr_step(s, u4:1);
    assert_eq((o.req_v, o.req.len), (u1:1, u11:1024));
}

// ---- scatter tests ----

#[test]
fn test_scatter_two_buffers_1k_ops() {
    // 2500B frame across two 1536B buffers:
    // buf 0 at 0x40000 (1536B) -> ops 1024 + 512
    // buf 1 at 0x50000 (964B)  -> op 964
    let s = rx_idle();
    let (s, _) = rx_step(s, RxI {
        phv_v: u1:1, phv: mk_phv(u8:2, u14:2500), ..ready(s, u4:0)
    });
    assert_eq(s.fsm, FSM_BUF);
    let (s, _) = rx_step(s, RxI {
        rec_v: u1:1, rec: mk_rec(u64:0x40000, u14:1536, u32:0xB1),
        ..ready(s, u4:0)
    });
    assert_eq(s.fsm, FSM_BUF);
    assert_eq(s.covered, u14:1536);
    let (s, _) = rx_step(s, RxI {
        rec_v: u1:1, rec: mk_rec(u64:0x50000, u14:1536, u32:0xB2),
        ..ready(s, u4:0)
    });
    assert_eq((s.fsm, s.nbuf, s.covered), (FSM_FRAME, u4:2, u14:2500));

    let (s, _) = rxr_step(s, u4:0);     // FRAME (cmds_sent = 1)
    let (s, o) = rxr_step(s, u4:1);
    assert_eq((o.req.addr, o.req.len), (u64:0x40000, u11:1024));
    let (s, o) = rxr_step(s, u4:1);
    assert_eq((o.req.addr, o.req.len), (u64:0x40400, u11:512));
    let (s, o) = rxr_step(s, u4:1);
    assert_eq((o.req.addr, o.req.len), (u64:0x50000, u11:964));
    assert_eq((s.fsm, s.cmds_sent), (FSM_DATA_WAIT, u4:4));

    let (s, _) = rxr_step(s, u4:4);
    assert_eq(s.fsm, FSM_CPL);
    // one completion per record, LAST only on the final buffer
    let (s, o) = rxr_step(s, u4:4);
    assert_eq(o.cpl, cpl_record(u32:0xB1, u1:0, u3:0, u14:1536,
                                u64:0x40000, u1:0));
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = rxr_step(s, u4:4);
    assert_eq(o.cpl, cpl_record(u32:0xB2, u1:0, u3:0, u14:964,
                                u64:0x50000, u1:1));
    assert_eq(s.fsm, FSM_IDLE);
}

#[test]
fn test_scatter_partial_last_buffer() {
    // 300B frame across two 256B buffers: the second is only partly used.
    let s = rx_idle();
    let (s, _) = rx_step(s, RxI {
        phv_v: u1:1, phv: mk_phv(u8:0, u14:300), ..ready(s, u4:0)
    });
    let (s, _) = rx_step(s, RxI {
        rec_v: u1:1, rec: mk_rec(u64:0x40000, u14:256, u32:1),
        ..ready(s, u4:0)
    });
    let (s, _) = rx_step(s, RxI {
        rec_v: u1:1, rec: mk_rec(u64:0x50000, u14:256, u32:2),
        ..ready(s, u4:0)
    });
    assert_eq((s.fsm, s.nbuf, s.covered), (FSM_FRAME, u4:2, u14:300));
    assert_eq(rd14(s.buf_written, u4:0), u14:256);
    assert_eq(rd14(s.buf_written, u4:1), u14:44);
}

#[test]
fn test_scatter_ops_never_straddle_a_buffer() {
    // 192B across 100B + 92B: ops are 100 then 92.
    let s = rx_idle();
    let (s, _) = rx_step(s, RxI {
        phv_v: u1:1, phv: mk_phv(u8:0, u14:192), ..ready(s, u4:0)
    });
    let (s, _) = rx_step(s, RxI {
        rec_v: u1:1, rec: mk_rec(u64:0x40000, u14:100, u32:1),
        ..ready(s, u4:0)
    });
    let (s, _) = rx_step(s, RxI {
        rec_v: u1:1, rec: mk_rec(u64:0x50000, u14:256, u32:2),
        ..ready(s, u4:0)
    });
    let (s, _) = rxr_step(s, u4:0);   // FRAME
    let (s, o) = rxr_step(s, u4:1);
    assert_eq((o.req.addr, o.req.len), (u64:0x40000, u11:100));
    let (s, o) = rxr_step(s, u4:1);
    assert_eq((o.req.addr, o.req.len), (u64:0x50000, u11:92));
    assert_eq((s.fsm, s.issued_b), (FSM_DATA_WAIT, u14:192));
}

#[test]
fn test_scatter_table_full_rejected() {
    // A frame needing more than MAX_SEG buffers is rejected, and every
    // record consumed still gets a completion.
    let s = rx_idle();
    let (s, _) = rx_step(s, RxI {
        phv_v: u1:1, phv: mk_phv(u8:0, u14:9000), ..ready(s, u4:0)
    });
    let (s, _) = for (i, (s, _)) in u32:0..u32:8 {
        rx_step(s, RxI {
            rec_v: u1:1,
            rec: mk_rec(u64:0x40000 + (i as u64) * u64:0x1000, u14:1024,
                        i as u32),
            ..ready(s, u4:0)
        })
    }((s, rx_idle_out()));
    assert_eq(s.nbuf, u4:8);
    // 8 x 1024 = 8192 < 9000: a ninth buffer would be needed
    let (s, _) = rx_step(s, RxI {
        rec_v: u1:1, rec: mk_rec(u64:0x90000, u14:1024, u32:99),
        ..ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err, s.cause), (FSM_FRAME, u1:1, CAUSE_REJECT));
    assert_eq(s.nbuf, u4:8);          // the ninth was not taken
}

#[test]
fn test_scatter_misaligned_second_buffer_discards() {
    let s = rx_idle();
    let (s, _) = rx_step(s, RxI {
        phv_v: u1:1, phv: mk_phv(u8:0, u14:256), ..ready(s, u4:0)
    });
    let (s, _) = rx_step(s, RxI {
        rec_v: u1:1, rec: mk_rec(u64:0x40000, u14:128, u32:1),
        ..ready(s, u4:0)
    });
    let (s, _) = rx_step(s, RxI {
        rec_v: u1:1, rec: mk_rec(u64:0x50040, u14:128, u32:2),
        ..ready(s, u4:0)
    });
    assert_eq((s.fsm, s.err, s.nbuf), (FSM_FRAME, u1:1, u4:2));
    // discard drains the frame; both records still complete
    let (s, _) = rxr_step(s, u4:0);
    assert_eq(s.fsm, FSM_DISC_WAIT);
    let (s, _) = rxr_step(s, u4:1);
    assert_eq(s.fsm, FSM_CPL);
    let (s, o) = rxr_step(s, u4:1);
    assert_eq(o.cpl, cpl_record(u32:1, u1:1, CAUSE_REJECT, u14:128,
                                u64:0x40000, u1:0));
    let (s, o) = rxr_step(s, u4:1);
    assert_eq(o.cpl, cpl_record(u32:2, u1:1, CAUSE_REJECT, u14:128,
                                u64:0x50040, u1:1));
    assert_eq(s.fsm, FSM_IDLE);
}
