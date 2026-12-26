// SPDX-License-Identifier: GPL-2.0
/*
 * nkl_nic.c — simple-nic NIC platform driver (KR260, Zynq MPSoC)
 *
 * Binds the PL NIC (pcie-sq/pcie-cq host-ring queue engines +
 * nic_tx/rx_mover_wb + ebuf/ibuf + mac10/phy10) as a Linux net_device.
 *
 * Four TX queues (window 0x9000) and four RX queues (0xA000), 4-byte
 * register stride; 256-entry TX rings and 512-entry RX rings of 16-byte
 * records. Each queue has its own completion NAPI and IRQ (TX SPI 121+q,
 * RX SPI 125+q); TX additionally has a per-queue qdisc lock, so -P flows
 * scale across cores. TX descriptors carry a host buffer (arbitrary
 * 1-byte alignment, 1..9000 B; the TX mover slices DMA reads at 128B
 * boundaries); RX descriptors carry a free buffer from the queue's
 * page_pool (128B aligned). Buffers are cacheable pages with streaming
 * DMA mappings (dma_map_single/dma_map_page + sync at each ownership
 * handoff): the platform has no CCI snoop, so dma_alloc_coherent lands
 * in Normal-NC memory whose CPU reads run at ~100-300 MB/s on the A53
 * (measured ~75 us per 9K frame of softirq, capping RX at ~0.7 Gbps).
 * Cacheable pages plus page_pool recycling removed that wall; the RX
 * mover's 128B alignment contract is met by page alignment.
 *
 * Completions are consumed via the CQ shadow-tail: the CQ engine
 * publishes a head/tail shadow to the CQ_WB address covering only
 * records already written to the ring, so a shadow read is a race-free
 * consumption bound (records complete in order). The driver drains from
 * its software head to the shadow tail, then writes CQ_HEAD back to
 * release credits. The 16-byte record carries {addr, len, cause, err,
 * cookie}; the driver consumes cookie & (NKL_RING-1) as the ring slot.
 *
 * Interrupts: a queue's CQ completion sets its qpend bit (TX 121+q, RX
 * 125+q). Each line has its own NAPI; the handler W1C-acks before
 * draining (PL post wins over a same-cycle ack, so ack-first is the live
 * discipline).
 *
 * Ring state persists in the driver across open/stop: stop quiesces
 * the rings (drains all completions) so the engine cursors stay in
 * lockstep with the software cursors.
 */

#include <asm/unaligned.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <net/checksum.h>
#include <linux/ethtool.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <net/page_pool/helpers.h>
#include <net/page_pool/types.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_net.h>
#include <linux/platform_device.h>
#include <linux/rtnetlink.h>

#define NKL_RING           256       /* TX ring == tx queue_pair RING_DEPTH */
#define NKL_TX_MAX_SEG     8
#define NKL_TX_WAKE_THRESH (NKL_TX_MAX_SEG * 2)
#define NKL_RX_RING     512       /* RX ring == rx queue_pair RING_DEPTH.
                                   * 256 x 16K pages starved the mover under
                                   * stack hold (oflow -> TCP retransmit cap
                                   * ~2.1G while the PL can deliver 5.6G in
                                   * drop mode); 1024 is not usable in the PL
                                   * (pcie_sq_engine clamps the ring-end
                                   * padding to 14 bits, so 1024 x 16 B
                                   * truncates to a zero-length fetch) */
/* RX scatter: a descriptor's len is that buffer's capacity (14 bits), so a
 * frame may be completed as several segments and assembled into one skb
 * with frags — no copy. One 16K page per frame is the measured best
 * setting: 4K segments triple the per-frame record/completion/page work
 * and RX fell over above 1 Gbps with them (90% loss at 3G jumbo). */
#define NKL_RX_PAGE_ORDER 2
#define NKL_RX_PAGE_SZ  (PAGE_SIZE << NKL_RX_PAGE_ORDER)
#define NKL_RX_SEG      (NKL_RX_PAGE_SZ - 1)   /* capacity field is 14 bits */

#define NKL_BUF_SZ      9216      /* bounce buffer; covers 9000 B jumbo (PL max-frame-bytes) */
#define NKL_BUF_ORDER   2         /* 16K page block per slot (>= NKL_BUF_SZ, 128B-aligned) */
#define NKL_BUF_PAGE_SZ (PAGE_SIZE << NKL_BUF_ORDER)

/* one cacheable bounce slot, streaming-mapped for the device */
struct nkl_buf {
    u8         *va;
    dma_addr_t  dma;
};

/* register window offsets (4-byte stride, served by the clk-domain
 * axil_regmap shell; macphy10_top is reached at 0xE000 via axil_cdc) */
#define TXW             0x9000
#define RXW             0xA000
#define NICW            0xC000
#define MACPHY          0xE000    /* macphy10_top shell via AXI-Lite CDC */

#define GT_CAPS         0x00
#define SERDES_CTRL     0x04      /* [11:8]=tx/rx data_rev+hdr_swap */
#define GT_ANALOG       0x08      /* [19:15]=maincursor [14:10]=diffctrl */
#define GT_STATUS       0x0C      /* [4:0]=tx/rx rst_done+clk+cdr stable */
#define MAC_CTRL        0x40      /* [0]=tx_en [1]=rx_en */

#define NKL_SERDES_CTRL_DEF 0x00000f00U
#define NKL_GT_ANALOG_DEF   0x00063000U
#define MAC_STATUS      0x44      /* [0]=tx_busy [1]=rx_busy ... */
#define MAC_TX_FRAMES   0x48
#define MAC_RX_FRAMES   0x4C
#define MAC_RX_ERR_F    0x50

#define Q_STRIDE        0x40      /* 16 32-bit regs per queue */
#define Q_SQ_BASE_LO    0x00
#define Q_SQ_BASE_HI    0x04
#define Q_SQ_TAIL       0x08
#define Q_SQ_WB_LO      0x0C
#define Q_SQ_WB_HI      0x10
#define Q_SQ_HEAD       0x14
#define Q_CQ_BASE_LO    0x18
#define Q_CQ_BASE_HI    0x1C
#define Q_CQ_HEAD       0x20
#define Q_CQ_WB_LO      0x24
#define Q_CQ_WB_HI      0x28
#define Q_CQ_TAIL       0x2C
#define Q_CTL           0x30
#define Q_STAT          0x34
#define Q_ERR           0x38
#define Q_IRQ           0x3C

#define NIC_MAGIC_OFF   0x00      /* "NKLN" */
#define NIC_STATUS      0x04      /* [6]=ibuf_low_water [5]=link_up */
#define NIC_IBUF_FREE   0x08      /* [8:0]=ibuf free blocks */
#define NIC_STEER_CTRL  0x18
#define NIC_EX_OFF(i)   (0x1C + (i) * 8)
#define NIC_EX_MASK(i)  (0x20 + (i) * 8)
#define NIC_RSS_FALLBACK 0x50

enum nkl_rss_type {
    NKL_RSS_TCP4,
    NKL_RSS_UDP4,
    NKL_RSS_TCP6,
    NKL_RSS_UDP6,
    NKL_RSS_IP4,
    NKL_RSS_IP6,
    NKL_RSS_TYPES,
};

/* debug: consume RX completions without building skbs (measures the
 * PL delivery ceiling, driver work reduced to repost+doorbell) */
static bool rx_drop;
module_param(rx_drop, bool, 0644);
/* Debug output: the per-second link_work register dump is opt-in so a
 * normal run stays quiet. */
static bool debug;
module_param(debug, bool, 0644);
MODULE_PARM_DESC(debug, "print the per-second SQ/steer/queue register dump");
static bool rss_enable = true;
module_param(rss_enable, bool, 0644);
MODULE_PARM_DESC(rss_enable, "enable PHV-time L3/L4 RSS flow-affinity steering");
static bool rss_norecycle;
module_param(rss_norecycle, bool, 0644);
MODULE_PARM_DESC(rss_norecycle, "do not mark RX skbs for page-pool recycle (diagnostic: bisecting cross-core page-pool wedges)");
/* In-place RX recovery, OFF by default. The pause primitive does unblock
 * the RX REINIT guard (measured: REINIT/ARM never landed on an idle link
 * before, and land after a pause), but a pause/re-arm on an *idle* link
 * leaves the RX mover wedged mid-frame with its rings drained (measured:
 * rx_busy stuck at 1, SQ_HEAD racing to SQ_TAIL, no completions), so the
 * path is not safe to arm automatically yet. With it off, an RX wedge only
 * sets needs_reload. */
static bool rx_recover;
module_param(rx_recover, bool, 0644);
/* How long a qctl command may sit in the engine mailbox before the
 * recovery gives up on that queue. */
static unsigned int qctl_timeout_us = 50000;
module_param(qctl_timeout_us, uint, 0644);
MODULE_PARM_DESC(qctl_timeout_us, "qctl mailbox poll budget in microseconds");
/* TX gather: one descriptor per contiguous piece of the skb, each mapped
 * straight to the DMA (no bounce copy or 128B prefix splitting). ON by
 * default — it is the zero-copy path. Set to 0 to force one bounce
 * record per frame (diagnostic). */
static bool tx_gather = true;
module_param(tx_gather, bool, 0644);
MODULE_PARM_DESC(tx_gather, "map each skb piece straight to DMA (0 = force the bounce-buffer copy path)");
static unsigned int tx_gather_min = 256;
module_param(tx_gather_min, uint, 0644);
MODULE_PARM_DESC(tx_gather_min, "minimum skb length (bytes) for zero-copy TX gather; shorter frames use one bounce descriptor");
static bool tx_xps = true;
module_param(tx_xps, bool, 0644);
MODULE_PARM_DESC(tx_xps, "XPS: CPU (q+1) transmits on TX queue q, whose completion IRQ is on CPU q");
MODULE_PARM_DESC(rx_recover, "attempt in-place RX queue recovery (unsafe on the current bitstream)");
MODULE_PARM_DESC(rx_drop, "drop RX frames in the driver (PL ceiling test)");

#define NIC_MAGIC       0x4e4b4c4e

/* PL i2c-host (SFP+ cage on the carrier sfp_iic bus) — the low page of
 * the same 64K window, asset contract: */
#define I2C_CTRL        0x0000  /* [0]=ENABLE [3]=BUS_CLEAR */
#define I2C_DIV         0x0004  /* [15:0]=lo [31:16]=hi clocks */
#define I2C_TIMEOUT     0x0008  /* clock-stretch timeout */
#define I2C_STATUS      0x000C  /* [7:6]=SDA/SCL high, [15:8]=tx fill,
                                 * [31:24]=done count */
#define I2C_IRQ_ST      0x0014  /* W1C; [1]=NACK */
#define I2C_TX_FIFO     0x1000  /* one full-width store pushes */
#define I2C_RX_FIFO     0x1004  /* read pops; [8]=valid */

#define I2C_ENT_READ    (1 << 8)
#define I2C_ENT_RESTART (1 << 9)
#define I2C_ENT_STOP    (1 << 10)

/* 16-byte record fields (little-endian).
 * Upper 64 bits (bytes 8..15) of a completion record pack:
 *   [13:0] len, [18:16] cause, [30] err, [31] last, [63:32] cookie.
 * Lower 64 bits (bytes 0..7) carry the TX buffer address or RX checksum/parse
 * metadata ({..., [17]=parsed, [16]=valid, [15:0]=raw_sum}).
 * Reading each 64-bit half once avoids multiple serial Normal-NC stalls on A53.
 */
#define CQE_LEN(hi)         ((u32)((hi) & 0x3fffULL))
#define CQE_CAUSE(hi)       ((u32)(((hi) >> 16) & 0x7ULL))
#define CQE_ERR(hi)         (!!((hi) & BIT_ULL(30)))
#define CQE_LAST(hi)        (!!((hi) & BIT_ULL(31)))
#define CQE_COOKIE(hi)      ((u32)((hi) >> 32))
#define NKL_CQ_BATCH        8

#ifndef NKL_NTXQ
#define NKL_NTXQ        4         /* TX queues in use (PL NQ=4); override for bench */
#endif

struct nkl_nic;

enum nkl_tx_map_type {
    NKL_TX_MAP_NONE = 0,    /* slot used its bounce buffer */
    NKL_TX_MAP_SINGLE,      /* dma_map_single() on skb linear head */
    NKL_TX_MAP_PAGE,        /* skb_frag_dma_map() on paged skb_frag_t */
};

/* one TX queue: rings, bounce pool, cursors, completion NAPI + IRQ.
 * The qdisc layer serializes producers per queue; the completion NAPI
 * runs on the IRQ core, so sq_tail (producer) and cq_head (consumer)
 * are cross-CPU — READ_ONCE/WRITE_ONCE on the shared cursors. */
struct nkl_txq {
    struct nkl_nic         *priv;
    struct napi_struct      napi;
    int                     irq;
    u8                     *sq;
    dma_addr_t              sq_dma;
    u8                     *cq;
    dma_addr_t              cq_dma;
    u32                    *cq_shadow;
    dma_addr_t              cq_shadow_dma;
    struct nkl_buf         *bufs;       /* [NKL_RING] */
    struct sk_buff        **skb;        /* [NKL_RING] */
    /* gather: a frame may span several descriptors. seg_map_type selects
     * bounce vs dma_unmap_single vs dma_unmap_page on completion, and
     * seg_last marks the frame's final segment, which owns the skb. */
    dma_addr_t             *seg_dma;      /* [NKL_RING] */
    u32                    *seg_len;      /* [NKL_RING] */
    u8                     *seg_map_type; /* [NKL_RING] enum nkl_tx_map_type */
    bool                   *seg_last;     /* [NKL_RING] */
    u32                     sq_tail;    /* next TX descriptor slot */
    u32                     sq_tail_hw; /* last sq_tail written to Q_SQ_TAIL */
    u32                     cq_head;    /* next TX completion */
    u64                     packets, bytes, dropped, errs;
    u64                     tx_frames, tx_linear, tx_aligned, tx_segs;
    bool                    ring_stopped;  /* stopped for a full ring (ours
                                            * to wake; dql stops are not) */
    /* no-progress watchdog (link_work): outstanding descriptors whose
     * completion head has not moved for NKL_TX_STALL_MS */
    u32                     stall_cq_head;
    unsigned long           stall_jiffies;
} ____cacheline_aligned_in_smp;

#ifndef NKL_NRXQ
#define NKL_NRXQ        4         /* RX queues (PL NQ=4); override for bench */
#endif

/* ---- pause / quiesce (RTL: NIC page 0xC03C..0xC048) ----
 * sink: the pair pops and discards its SQ records instead of feeding the
 * mover, and stops accepting the mover's CQ records. rx_phv: no new frame
 * enters the RX mover. drained: no fetch in flight, nothing left being
 * written into the host ring. The mover must be idle before the sink, or a
 * half-drained frame gets spliced across two buffers. */
#define NIC_PAUSE_CTRL      0x3C
#define NIC_PAUSE_STAT      0x40
#define NIC_SINK_CNT_TX     0x44
#define NIC_SINK_CNT_RX     0x48
#define PAUSE_TX_DRAINED    BIT(0)
#define PAUSE_RX_DRAINED    BIT(1)
#define PAUSE_TX_BUSY       BIT(2)
#define PAUSE_RX_BUSY       BIT(3)
/* mover idle = nothing in flight *and* no free-buffer record held. Records
 * fetched from the SQ rings sit in the mover's per-queue FIFOs until a frame
 * consumes them, so `drained` (engines caught up, CQ tail stable) does not
 * mean the mover is empty — and REINITing under held records leaves the mover
 * completing buffers the host has already recycled. */
#define PAUSE_TX_IDLE       BIT(4)
#define PAUSE_RX_IDLE       BIT(5)
#define PAUSE_SINK_TX       BIT(0)
#define PAUSE_PHV_RX        BIT(1)
#define PAUSE_SINK_RX       BIT(2)
#define NKL_PAUSE_TIMEOUT_US 2000000

/* ---- queue-pair recovery (nkl_recover) ---- */
/* NIC-window rows the queue-pair wrapper exposes for the SQ engines and
 * the DMA engine. err_hold_q is sticky and REINIT does NOT clear it (it
 * clears head/inflight/halt/ena), so a *change* in these rows is the only
 * reliable "new event" signal. */
#define NIC_SQERR_RX        0x0C    /* sticky SQ-engine err row, RX pair */
#define NIC_SQERR_TX        0x10    /* sticky SQ-engine err row, TX pair */
#define NIC_DMA_ERR         0x14    /* bit0: axi_dma_engine sticky error */
#define SQ_ERR_QCTL_OOR     BIT(24) /* qctl with qid >= NQ */
#define SQ_ERR_FETCH        BIT(25) /* fetch error: queue halted until REINIT */
/* QCTL is a single-slot mailbox shared by every queue and both engines.
 * The op codes are the queue-engine vocabulary:
 *   RESET  - disarm and clear cursors; lands only after the engine's
 *            drain guard passes.
 *   ENABLE - arm fetch (SQ only; the CQ ignores it).
 * QCTL_STAT (row 13) = {..., busy, cq_rdy, sq_rdy, mb_qid, mb_op}. The
 * busy bit stays set until both engines have consumed the pending command,
 * so polling it after ENABLE is what proves the preceding RESET landed
 * (see nkl_qctl). The rdy/qid/op fields are diagnostic. */
#define NKL_QCTL_RESET      0
#define NKL_QCTL_ENABLE     1
#define QCTL_STAT_SQ_RDY    BIT(6)
#define QCTL_STAT_CQ_RDY    BIT(7)
#define QCTL_STAT_BUSY      BIT(8)  /* command still in the mailbox (qc_vld) */

#define NKL_IBUF_BLOCKS         256     /* eth-ibuf NUM_BLOCKS == free_count max */
#define NKL_QCTL_TIMEOUT_US     50000
#define NKL_RECOVER_COOLDOWN_MS 10000
#define NKL_RECOVER_MAX         5
#define NKL_TX_STALL_MS         500
#define NKL_RX_STALL_MS         2000

enum nkl_recover_reason {
    NKL_REC_NONE = 0,
    NKL_REC_MANUAL,
    NKL_REC_TX_TIMEOUT,
    NKL_REC_SQ_ERR,
    NKL_REC_TX_STALL,
    NKL_REC_RX_STALL,
    NKL_REC_DMA_ERR,
};

/* single instance (one PL NIC per board): the module-param trigger has no
 * other way to reach the private state */
static struct nkl_nic *nkl_global;

/* one RX queue: rings, cursors, NAPI + IRQ, and its OWN buffer table.
 * Pages never migrate between queues: a completion carries the slot
 * index inside this queue's ring (cookie & (NKL_RX_RING-1)) and the
 * replacement page goes straight back onto the same queue. That is what
 * keeps the per-packet cost at ~25 us with several queues active — a
 * shared table made every completion free a page on one core and
 * allocate it on another (measured 143 us/pkt).
 * The PL completion qid is the buffer's own queue while steering is off
 * (so posting on all four queues spreads the traffic with no migration);
 * with RSS-lite on it is the hash, which needs the mover to fetch the
 * buffer from the hashed queue. */
struct nkl_rxq {
    struct nkl_nic         *priv;
    struct napi_struct      napi;
    int                     irq;
    u8                     *sq;
    dma_addr_t              sq_dma;
    u8                     *cq;
    dma_addr_t              cq_dma;
    u32                    *cq_shadow;
    dma_addr_t              cq_shadow_dma;
    u32                     sq_tail;
    u32                     cq_head;
    struct page_pool       *pool;   /* per-queue: allocs are NAPI-local */
    struct page            *pages[NKL_RX_RING];   /* this queue's buffers */
    struct sk_buff         *cur_skb;   /* frame being assembled from segments */
    u16                     cur_nfrag;
    u64                     packets, bytes, dropped, errs;
    u64                     rx_segs;
    /* recovery: completion cookies carry a generation, and the buffers a
     * REINIT orphaned stay quarantined (the mover may still write them) */
    u16                     gen;
    bool                    discard;    /* drain mode: no skb, just consume */
    bool                    qpending;   /* a quarantined generation is held */
    struct page            *qpages[NKL_RX_RING];
    u64                     stale;      /* records from an older generation */
    u32                     stall_cq_head;
    unsigned long           stall_jiffies;
} ____cacheline_aligned_in_smp;

struct nkl_nic {
    struct device          *dev;
    struct net_device      *ndev;
    void __iomem           *base;

    struct nkl_txq          txq[NKL_NTXQ];
    struct nkl_rxq          rxq[NKL_NRXQ];
    u32                    *shadow_page;   /* coherent, 4B per queue */
    dma_addr_t              shadow_page_dma;

    /* zero-copy RX: completed pages are handed to the stack via
     * napi_build_skb + skb_mark_for_recycle. The page table lives in
     * nkl_rxq (per queue, no migration) and each queue has its own
     * pool — the pool alloc side is single-consumer by design and each
     * queue's NAPI allocates only from its own. */

    u32                     rss_mask[NKL_RSS_TYPES];

    /* stats */
    u64                     rx_packets, rx_bytes, rx_dropped;
    u64                     rx_errs;

    /* live link monitoring (no link IRQ in the PL; poll NIC_STATUS) */
    struct delayed_work     link_work;

    /* queue-pair recovery: runs in process context under rtnl */
    struct work_struct      reset_work;
    bool                    recover_pending;
    enum nkl_recover_reason pending_reason;
    unsigned long           last_recover;
    u32                     recover_count;
    u32                     recover_reason;
    bool                    recover_dirty;   /* ibuf did not fully drain */
    bool                    tx_degraded;     /* TX left halted, needs reload */
    bool                    needs_reload;    /* stop trying: reload the app */
    bool                    recovering;      /* rings are being rebuilt */
    bool                    paused;          /* host rings quiesced */
    u32                     pause_sink_rx;  /* RX sink count at pause time */
    u32                     sq_err_rx, sq_err_tx, dma_err;
    u32                     ibuf_free_min;
    bool                    ibuf_min_init;

    /* SFP EEPROM access via the PL i2c-host (process context) */
    struct mutex            sfp_lock;
    bool                    sfp_ready;

    /* AXI probe mailbox (completion cookie bit31 routes here) */
    bool                    probe_done;
    bool                    probe_err;
    u32                     probe_cycles;
    u32                     probe_bytes;
};

static inline u32 nkl_rd(struct nkl_nic *priv, u32 off)
{
    return readl(priv->base + off);
}

static inline void nkl_wr(struct nkl_nic *priv, u32 off, u32 val)
{
    writel(val, priv->base + off);
}

static void nkl_rss_apply(struct nkl_nic *priv);

/* ---- bounce buffer pool ---- */

/* Cacheable page per slot + one streaming map held for the module
 * lifetime; ownership flips with dma_sync_single_for_{device,cpu} at
 * each handoff (the DMA API does the cvac/civac maintenance — the
 * platform contract proven in gotchas 6/7). */
static int nkl_buf_alloc(struct device *dev, struct nkl_buf *b)
{
    /* __GFP_COMP: RX slots are handed to the stack via build_skb, whose
     * free path put_page()s the head — only a compound page frees the
     * whole block that way */
    b->va = (u8 *)__get_free_pages(GFP_KERNEL | __GFP_COMP, NKL_BUF_ORDER);
    if (!b->va)
        return -ENOMEM;
    b->dma = dma_map_single(dev, b->va, NKL_BUF_SZ, DMA_TO_DEVICE);
    if (dma_mapping_error(dev, b->dma)) {
        free_pages((unsigned long)b->va, NKL_BUF_ORDER);
        b->va = NULL;
        return -ENOMEM;
    }
    return 0;
}

static void nkl_buf_free(struct device *dev, struct nkl_buf *b)
{
    if (!b->va)
        return;
    dma_unmap_single(dev, b->dma, NKL_BUF_SZ, DMA_TO_DEVICE);
    free_pages((unsigned long)b->va, NKL_BUF_ORDER);
    b->va = NULL;
}

/* sync only what the device will read: a full-buffer clean costs 144
 * line ops to PoC on the A53 (~30us) — ruinous for small frames (perf
 * showed __pi_dcache_clean_poc at ~27% of the RX core, mostly ACKs) */
static void nkl_buf_sync_dev(struct nkl_nic *priv, struct nkl_buf *b,
                             u32 len)
{
    dma_sync_single_for_device(priv->dev, b->dma, len, DMA_TO_DEVICE);
}

/* TO_DEVICE buffers: the device never writes them, so returning
 * ownership to the CPU is a no-op on arm64 — kept for API formality */
static void nkl_buf_sync_cpu(struct nkl_nic *priv, struct nkl_buf *b)
{
    dma_sync_single_for_cpu(priv->dev, b->dma, NKL_BUF_SZ,
                            DMA_TO_DEVICE);
}

/* ---- descriptor record helpers ---- */

/* bit 78 of the record is MORE: another segment of this frame follows.
 * It lives in the high byte of the 16-bit len field, which is zero for
 * every length <= FRAME_MAX, so it never collides. */
static bool nkl_tx_csum_hw(const struct sk_buff *skb)
{
    int start = skb_checksum_start_offset(skb);
    unsigned int off = skb->csum_offset;

    return skb->ip_summed == CHECKSUM_PARTIAL && start >= 0 &&
           start <= 255 && off <= 255 && start + off + 2 <= skb->len;
}

static void nkl_tx_desc(struct nkl_txq *txq, u32 cursor, dma_addr_t addr,
                        u32 len, u32 cookie, bool more,
                        const struct sk_buff *skb, bool csum_first)
{
    __le64 *rec64 = (__le64 *)(txq->sq + ((cursor & (NKL_RING - 1)) << 4));
    bool hw_csum = csum_first && skb && nkl_tx_csum_hw(skb);
    /* Bit 78 (hi[14]) is MORE; bit 79 (hi[15]) is csum_en; [87:80] start;
     * [95:88] offset; [127:96] cookie. Two 64-bit stores coalesce into one
     * 128-bit Normal-NC write on ARM64 instead of 6 narrow stores. */
    u64 hi = ((u64)(len & 0x3fff)) |
             (more ? BIT_ULL(14) : 0) |
             (hw_csum ? (BIT_ULL(15) |
                         ((u64)(u8)skb_checksum_start_offset(skb) << 16) |
                         ((u64)(u8)skb->csum_offset << 24)) : 0) |
             ((u64)cookie << 32);

    WRITE_ONCE(rec64[0], cpu_to_le64((u64)addr));
    WRITE_ONCE(rec64[1], cpu_to_le64(hi));
}

static void nkl_rx_desc(struct nkl_rxq *rxq, u32 cursor, dma_addr_t addr,
                        u32 cap, u32 cookie)
{
    __le64 *rec64 = (__le64 *)(rxq->sq + ((cursor & (NKL_RX_RING - 1)) << 4));
    /* len[13:0] = this buffer's capacity; 0 means "any frame" (legacy) */
    u64 hi = ((u64)(cap & 0x3fff)) | ((u64)cookie << 32);

    WRITE_ONCE(rec64[0], cpu_to_le64((u64)addr));
    WRITE_ONCE(rec64[1], cpu_to_le64(hi));
}

/* Completion cookies carry a generation in bits [30:16] (bit 31 stays
 * reserved for the AXI probe). REINIT clears the queue engine but not the
 * mover, so records it still owes from before the REINIT land in the new
 * CQ ring: the generation is what tells them apart from this ring's own
 * completions, and their buffers are the quarantined ones. */
static inline u32 nkl_rx_cookie(struct nkl_rxq *rxq, u32 slot)
{
    return ((u32)(rxq->gen & 0x7fff) << 16) | (slot & 0xffff);
}

/* ---- TX completion drain (per queue) ---- */

static inline void nkl_tx_unmap_slot(struct nkl_nic *priv,
                                     struct nkl_txq *txq, u32 slot)
{
    switch (txq->seg_map_type[slot]) {
    case NKL_TX_MAP_SINGLE:
        dma_unmap_single(priv->dev, txq->seg_dma[slot],
                         txq->seg_len[slot], DMA_TO_DEVICE);
        break;
    case NKL_TX_MAP_PAGE:
        dma_unmap_page(priv->dev, txq->seg_dma[slot],
                       txq->seg_len[slot], DMA_TO_DEVICE);
        break;
    default:
        break;
    }
    txq->seg_map_type[slot] = NKL_TX_MAP_NONE;
    txq->seg_dma[slot] = 0;
}

static void nkl_tx_complete(struct nkl_txq *txq, int budget)
{
    struct nkl_nic *priv = txq->priv;
    struct net_device *ndev = priv->ndev;
    struct netdev_queue *ndq = netdev_get_tx_queue(ndev, txq - priv->txq);
    u32 win = TXW + (txq - priv->txq) * Q_STRIDE;
    u32 cq_head = txq->cq_head;
    u32 cq_head0 = cq_head;
    u32 cpl_pkts = 0, cpl_bytes = 0;
    /* the CQ engine publishes a head shadow that covers only records
     * whose host-ring writes have been accepted (relax=0 fence); a
     * shadow read is a safe consumption bound. It lives in NC coherent
     * memory (~1us per read on the A53), so read it once per batch and
     * refresh only when the batch is exhausted. */
    u32 tail = READ_ONCE(*txq->cq_shadow);

    if (cq_head != tail)
        dma_rmb();  /* records covered by the shadow are visible */

    for (;;) {
        u64 hi[NKL_CQ_BATCH];
        u32 avail, n, i;

        if (cq_head == tail) {
            tail = READ_ONCE(*txq->cq_shadow);
            if (cq_head == tail)
                break;
            dma_rmb();  /* records covered by refreshed shadow are visible */
        }

        avail = tail - cq_head;
        n = min_t(u32, avail, NKL_CQ_BATCH);
        /* Pull upper 64 bits of up to NKL_CQ_BATCH CQEs in one tight loop so
         * the in-order A53 overlaps Normal-NC DDR read latency instead of
         * stalling serially on cookie/err/len per descriptor. */
        for (i = 0; i < n; i++) {
            const __le64 *rec64 =
                (const __le64 *)(txq->cq + (((cq_head + i) & (NKL_RING - 1)) << 4));
            hi[i] = le64_to_cpu(READ_ONCE(rec64[1]));
        }

        for (i = 0; i < n; i++) {
            u64 h = hi[i];
            u32 cookie = CQE_COOKIE(h);
            u32 slot;

            if (unlikely(cookie & BIT(31))) {
                const u8 *rec = txq->cq + (((cq_head + i) & (NKL_RING - 1)) << 4);
                /* AXI probe completion: addr = {bytes, cycles} */
                priv->probe_cycles = get_unaligned_le32(rec);
                priv->probe_bytes = get_unaligned_le32(rec + 4);
                priv->probe_err = CQE_ERR(h);
                smp_wmb();
                priv->probe_done = true;
                continue;
            }
            slot = cookie & (NKL_RING - 1);
            /* BQL: every descriptor that leaves the ring counts against the
             * bytes reported at xmit, including errored ones (the frame is no
             * longer occupying the ring either way). Use the length we queued
             * (seg_len), not CQE_LEN: an errored completion may report len 0,
             * and dql must still get back exactly the bytes it was given or it
             * keeps the queue stopped. A gathered frame reports its packet
             * once, at the final segment. */
            cpl_bytes += txq->seg_len[slot];
            if (txq->seg_last[slot])
                cpl_pkts++;
            /* device is done with the slot: unmap an in-place segment, or hand
             * the bounce buffer back to the CPU */
            if (txq->seg_map_type[slot] != NKL_TX_MAP_NONE)
                nkl_tx_unmap_slot(priv, txq, slot);
            else
                nkl_buf_sync_cpu(priv, &txq->bufs[slot]);
            txq->seg_len[slot] = 0;
            if (unlikely(CQE_ERR(h))) {
                const u8 *rec = txq->cq + (((cq_head + i) & (NKL_RING - 1)) << 4);
                txq->dropped++;
                txq->errs++;
                dev_warn_ratelimited(priv->dev,
                                     "TX completion err cause=%u "
                                     "addr=0x%llx len=%u cookie=0x%x\n",
                                     CQE_CAUSE(h),
                                     get_unaligned_le64(rec),
                                     CQE_LEN(h), cookie);
            } else {
                /* a gathered frame completes once per segment: bytes add up,
                 * the packet count belongs to the final segment */
                txq->bytes += CQE_LEN(h);
                if (txq->seg_last[slot])
                    txq->packets++;
            }
            if (txq->skb[slot]) {
                napi_consume_skb(txq->skb[slot], budget);
                txq->skb[slot] = NULL;
            }
            txq->seg_last[slot] = false;
        }
        cq_head += n;
    }
    if (cq_head != cq_head0) {
        WRITE_ONCE(txq->cq_head, cq_head);
        /* credit release */
        nkl_wr(priv, win + Q_CQ_HEAD, cq_head);

        /* BQL: hand the completed bytes back to dql. This is what may wake a
         * queue that netdev_tx_sent_queue() stopped on its byte budget. */
        if (cpl_pkts || cpl_bytes)
            netdev_tx_completed_queue(ndq, cpl_pkts, cpl_bytes);
    }

    /* A ring-full stop is ours to release. Do not wake a dql-stopped queue
     * here: dql decides that above from the completion byte budget, and a
     * blind wake would defeat the point of BQL. Pair with smp_mb() after
     * publishing cq_head so a concurrent proactive stop in nkl_tx_commit()
     * cannot miss this drain. */
    smp_mb();
    if (!READ_ONCE(priv->recovering) && READ_ONCE(txq->ring_stopped) &&
        READ_ONCE(txq->sq_tail) - cq_head <= NKL_RING - NKL_TX_WAKE_THRESH) {
        WRITE_ONCE(txq->ring_stopped, false);
        netif_wake_subqueue(ndev, txq - priv->txq);
    }
}

/* ---- RX: completion drain + buffer repost (CQ1/SQ1) ---- */

/* Zero-copy RX via page_pool. History: the bounce copy capped RX at
 * ~1.5 Gbps (flat across MSS — the A53's cold-src/cold-dst memcpy
 * rate), and a naive per-packet build_skb (fresh alloc + dma_map per
 * completion) was WORSE (0.9 Gbps: alloc/map/unmap/cross-core-free
 * churn). page_pool recycles the pages and amortizes the mapping:
 * the completed page goes to the stack with skb_mark_for_recycle and
 * returns to the pool when the skb dies, wherever that happens. */

static inline u32 rxq_qid(struct nkl_rxq *rxq)
{
    return rxq - rxq->priv->rxq;
}

/* fetch a page for global slot `slot` and post it on queue `rxq`; on
 * allocation failure the slot stays empty (RX degrades, never wedges) */
static bool nkl_rx_post(struct nkl_rxq *rxq, u32 slot)
{
    struct page *pg = page_pool_dev_alloc_pages(rxq->pool);

    if (unlikely(!pg)) {
        netdev_warn(rxq->priv->ndev, "rx page alloc failed\n");
        return false;
    }
    rxq->pages[slot] = pg;
    nkl_rx_desc(rxq, rxq->sq_tail, page_pool_get_dma_addr(pg), NKL_RX_SEG,
                nkl_rx_cookie(rxq, slot));
    rxq->sq_tail++;
    return true;
}

/* Post a descriptor for `slot`'s buffer. Refuses when the driver's view of
 * the ring is already full: after a pause the RX sink dropped records the
 * engine had already fetched, so their completions never arrive and
 * sq_tail - cq_head over-counts. Without this guard sq_tail would lap the
 * engine's fetch head and overwrite descriptors it has not fetched yet. */
static inline bool nkl_rx_repost(struct nkl_rxq *rxq, dma_addr_t dma, u32 slot)
{
    if (unlikely(rxq->sq_tail - rxq->cq_head >= NKL_RX_RING))
        return false;
    nkl_rx_desc(rxq, rxq->sq_tail, dma, NKL_RX_SEG,
                nkl_rx_cookie(rxq, slot));
    rxq->sq_tail++;
    return true;
}

/* Post the page this slot already owns (re-arm path); allocate only when the
 * slot is empty. A plain re-arm must not leak the old pages. */
static inline bool nkl_rx_post_owned(struct nkl_rxq *rxq, u32 slot)
{
    if (!rxq->pages[slot])
        return nkl_rx_post(rxq, slot);
    nkl_rx_desc(rxq, rxq->sq_tail,
                page_pool_get_dma_addr(rxq->pages[slot]), NKL_RX_SEG,
                nkl_rx_cookie(rxq, slot));
    rxq->sq_tail++;
    return true;
}

/* Drop the frame being assembled: its head page and frags go back to the
 * pool through the skb's free path. */
static void nkl_rx_frame_drop(struct nkl_rxq *rxq)
{
    if (rxq->cur_skb) {
        napi_consume_skb(rxq->cur_skb, 0);
        rxq->cur_skb = NULL;
        rxq->cur_nfrag = 0;
    }
}

/* the page is no longer referenced by any descriptor: give it back */
static inline void nkl_rx_drop_page(struct nkl_rxq *rxq, u32 slot)
{
    if (rxq->pages[slot]) {
        page_pool_put_full_page(rxq->pool, rxq->pages[slot], false);
        rxq->pages[slot] = NULL;
    }
}

static int nkl_rx_poll(struct nkl_rxq *rxq, int budget)
{
    struct nkl_nic *priv = rxq->priv;
    struct net_device *ndev = priv->ndev;
    int work = 0;
    u32 tail0 = rxq->sq_tail;
    /* see nkl_tx_complete: the NC shadow read is per-batch, not per
     * packet */
    u32 tail = READ_ONCE(*rxq->cq_shadow);

    if (rxq->cq_head != tail)
        dma_rmb();

    while (work < budget) {
        u64 lo_b[NKL_CQ_BATCH], hi_b[NKL_CQ_BATCH];
        u32 avail, n, i;

        if (rxq->cq_head == tail) {
            tail = READ_ONCE(*rxq->cq_shadow);
            if (rxq->cq_head == tail)
                break;
            dma_rmb();
        }

        avail = tail - rxq->cq_head;
        n = min_t(u32, min_t(u32, avail, (u32)(budget - work)), NKL_CQ_BATCH);
        for (i = 0; i < n; i++) {
            const __le64 *rec64 =
                (const __le64 *)(rxq->cq + (((rxq->cq_head + i) & (NKL_RX_RING - 1)) << 4));
            lo_b[i] = le64_to_cpu(READ_ONCE(rec64[0]));
            hi_b[i] = le64_to_cpu(READ_ONCE(rec64[1]));
        }

        for (i = 0; i < n; i++) {
            u64 lo = lo_b[i];
            u64 hi = hi_b[i];
            u32 len = CQE_LEN(hi);
            u32 cookie = CQE_COOKIE(hi);
            u32 slot = cookie & (NKL_RX_RING - 1);
            struct page *pg;
            bool handed_off = false;

            rxq->rx_segs++;

            if (unlikely(((cookie >> 16) & 0x7fff) != (rxq->gen & 0x7fff))) {
                /* a record the mover still owed from before the last REINIT.
                 * Its buffer is quarantined and this ring's slot is already
                 * posted, so there is nothing to hand back and nothing to
                 * repost: just consume the record. */
                rxq->stale++;
                rxq->cq_head++;
                work++;
                continue;
            }

            if (unlikely(rx_drop || rxq->discard)) {
                rxq->packets++;
                rxq->bytes += len;
                nkl_rx_frame_drop(rxq);
                if (!nkl_rx_repost(rxq,
                                   page_pool_get_dma_addr(rxq->pages[slot]),
                                   slot))
                    nkl_rx_drop_page(rxq, slot);
                rxq->cq_head++;
                work++;
                continue;
            }

            pg = rxq->pages[slot];

            if (unlikely(CQE_ERR(hi) || !len || len > NKL_RX_SEG)) {
                rxq->dropped++;
                rxq->errs++;
                /* an errored or empty segment kills the frame in progress */
                nkl_rx_frame_drop(rxq);
                /* page untouched by the CPU: repost it as-is */
                if (!nkl_rx_repost(rxq, page_pool_get_dma_addr(pg), slot))
                    nkl_rx_drop_page(rxq, slot);
                rxq->cq_head++;
                work++;
                continue;
            }

            /* the device wrote this segment; take CPU ownership */
            dma_sync_single_for_cpu(priv->dev, page_pool_get_dma_addr(pg), len,
                                    DMA_FROM_DEVICE);

            if (!rxq->cur_skb) {
                /* first segment of the frame becomes the skb head */
                struct sk_buff *skb = napi_build_skb(page_address(pg),
                                                     NKL_RX_PAGE_SZ);

                if (likely(skb)) {
                    skb_put(skb, len);
                    /* DIAGNOSTIC (rss_norecycle=1): recycle disabled to bisect
                     * cross-core napi_pp_put_page wedges seen before the RX
                     * rings were pinned per queue. */
                    if (!rss_norecycle)
                        skb_mark_for_recycle(skb);
                    rxq->cur_skb = skb;
                    rxq->cur_nfrag = 0;
                    handed_off = true;
                } else {
                    rxq->dropped++;
                    nkl_rx_frame_drop(rxq);
                }
            } else {
                /* further segments become frags: still zero-copy, and the
                 * pages recycle through the skb's free path */
                skb_fill_page_desc(rxq->cur_skb, rxq->cur_nfrag++, pg, 0, len);
                handed_off = true;
            }

            if (rxq->cur_skb && CQE_LAST(hi)) {
                struct sk_buff *skb = rxq->cur_skb;
                u8 csum_flags = (u8)(lo >> 16);
                u16 hw_sum = (u16)(lo & 0xffffULL);

                rxq->cur_skb = NULL;
                rxq->cur_nfrag = 0;

                /* The mover folds the frame sum into every completion of the
                 * frame, so the LAST one carries the finished value. A valid
                 * parsed record covers untagged and 802.1Q/802.1ad IPv4/IPv6
                 * without reading packet headers. Other frames retain the
                 * EtherType fallback. */
                if ((ndev->features & NETIF_F_RXCSUM) && skb->len > ETH_HLEN) {
                    if ((csum_flags & 0x03) == 0x03) {
                        if (IS_ENABLED(CONFIG_CPU_BIG_ENDIAN))
                            skb->csum = (__force __wsum)(__sum16)hw_sum;
                        else
                            skb->csum = (__force __wsum)(__sum16)swab16(hw_sum);
                        skb->ip_summed = CHECKSUM_COMPLETE;
                    } else {
                        __be16 proto = ((struct ethhdr *)skb->data)->h_proto;

                        if (proto == htons(ETH_P_IP) ||
                            proto == htons(ETH_P_IPV6)) {
                            if (csum_flags & 0x01) {
                                if (IS_ENABLED(CONFIG_CPU_BIG_ENDIAN))
                                    skb->csum = (__force __wsum)(__sum16)hw_sum;
                                else
                                    skb->csum = (__force __wsum)(__sum16)swab16(hw_sum);
                            } else {
                                skb->csum = csum_partial(skb->data + ETH_HLEN,
                                                         skb->len - ETH_HLEN, 0);
                            }
                            skb->ip_summed = CHECKSUM_COMPLETE;
                        }
                    }
                }
                skb->protocol = eth_type_trans(skb, ndev);
                /* account before the handoff: napi_gro_receive() consumes the
                 * skb (it may merge it into an earlier one and free it), so
                 * reading skb->len afterwards reported the merged length and
                 * inflated rx_bytes by the GRO batch factor */
                rxq->packets++;
                rxq->bytes += skb->len;
                napi_gro_receive(&rxq->napi, skb);
            }

            if (handed_off) {
                /* the segment page belongs to the skb now: the slot needs a
                 * fresh one. NULL marks "not posted" so a later open() tops
                 * up missing slots. */
                struct page *newpg = page_pool_dev_alloc_pages(rxq->pool);

                rxq->pages[slot] = newpg;
                if (unlikely(!newpg)) {
                    dev_warn_ratelimited(priv->dev, "rx page alloc failed\n");
                } else if (!nkl_rx_repost(rxq,
                                          page_pool_get_dma_addr(newpg), slot)) {
                    nkl_rx_drop_page(rxq, slot);
                }
            } else if (!nkl_rx_repost(rxq, page_pool_get_dma_addr(pg), slot)) {
                nkl_rx_drop_page(rxq, slot);
            }

            rxq->cq_head++;
            work++;
        }
    }

    if (rxq->sq_tail != tail0) {
        wmb();  /* descriptors visible before the doorbell */
        nkl_wr(priv, RXW + rxq_qid(rxq) * Q_STRIDE + Q_SQ_TAIL, rxq->sq_tail);
    }
    if (work)
        nkl_wr(priv, RXW + rxq_qid(rxq) * Q_STRIDE + Q_CQ_HEAD, rxq->cq_head);
    return work;
}

/* ---- NAPI + interrupts ---- */

static int nkl_tx_poll(struct napi_struct *napi, int budget)
{
    struct nkl_txq *txq = container_of(napi, struct nkl_txq, napi);

    nkl_tx_complete(txq, budget);
    /* Respect napi_complete_done()'s return value: when napi_defer_hard_irqs
     * + gro_flush_timeout is active, it returns false and re-arms the NAPI
     * timer while keeping the hard IRQ masked; unmasking unconditionally
     * would break deferral and risk an imbalanced enable_irq(). */
    if (napi_complete_done(napi, 0))
        enable_irq(txq->irq);
    return 0;
}

static int nkl_rx_napi_poll(struct napi_struct *napi, int budget)
{
    struct nkl_rxq *rxq = container_of(napi, struct nkl_rxq, napi);
    int work = nkl_rx_poll(rxq, budget);

    /* Unmask only when napi_complete_done() returns true (hard IRQ deferral
     * keeps the line masked across timer-driven polls; once unmasked, a
     * completion posted after the last drain re-raises the level line). */
    if (work < budget && napi_complete_done(napi, work))
        enable_irq(rxq->irq);
    return work;
}

static irqreturn_t nkl_tx_irq(int irq, void *data)
{
    struct nkl_txq *txq = data;
    struct nkl_nic *priv = txq->priv;
    u32 win = TXW + (txq - priv->txq) * Q_STRIDE;
    u32 st = nkl_rd(priv, win + Q_IRQ);

    if (!(st & 0x1))
        return IRQ_NONE;
    /* ack-then-drain: a post wins over a same-cycle ack in the PL */
    nkl_wr(priv, win + Q_IRQ, 0x1);
    if (napi_schedule_prep(&txq->napi)) {
        disable_irq_nosync(txq->irq);
        __napi_schedule(&txq->napi);
    }
    return IRQ_HANDLED;
}

static irqreturn_t nkl_rx_irq(int irq, void *data)
{
    struct nkl_rxq *rxq = data;
    struct nkl_nic *priv = rxq->priv;
    u32 win = RXW + rxq_qid(rxq) * Q_STRIDE;
    u32 st = nkl_rd(priv, win + Q_IRQ);

    if (!(st & 0x1))
        return IRQ_NONE;
    nkl_wr(priv, win + Q_IRQ, 0x1);
    /* the CQ engine's idle-flush publish re-raises the level line
     * several times per burst (measured ~160K irq/s at 23Kpps — 7 per
     * packet); mask until the NAPI poll completes */
    if (napi_schedule_prep(&rxq->napi)) {
        disable_irq_nosync(rxq->irq);
        __napi_schedule(&rxq->napi);
    }
    return IRQ_HANDLED;
}

/* netpoll hook: netconsole/kgdb/panic paths poll the device with IRQs off.
 * Schedule every queue's NAPI the same way the hardirq does: only mask the
 * line if a poll was actually armed, so the enable_irq() in the poll stays
 * balanced (a queue already scheduled is left to its existing poll). */
static void nkl_poll_controller(struct net_device *ndev)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    int q;

    for (q = 0; q < NKL_NTXQ; q++)
        if (napi_schedule_prep(&priv->txq[q].napi)) {
            disable_irq_nosync(priv->txq[q].irq);
            __napi_schedule(&priv->txq[q].napi);
        }
    for (q = 0; q < NKL_NRXQ; q++)
        if (napi_schedule_prep(&priv->rxq[q].napi)) {
            disable_irq_nosync(priv->rxq[q].irq);
            __napi_schedule(&priv->rxq[q].napi);
        }
}

/* ---- TX gather ----
 * One frame = up to NKL_TX_MAX_SEG descriptors, one per contiguous piece of
 * the skb (linear head + paged frags). The TX mover accepts arbitrary 1-byte
 * host alignment and slices reads at 128B boundaries, so every piece maps
 * straight to DMA in place with no bounce-prefix splitting. */

/* Defensive per-descriptor room check at `cursor`. With 1 descriptor per skb
 * piece, the caller's `nseg <= room` pre-check is an exact bound, and this
 * guard guarantees we can never overwrite an in-flight slot. */
static inline bool nkl_tx_room(struct nkl_txq *txq, u32 cursor)
{
    return (cursor - READ_ONCE(txq->cq_head)) < NKL_RING;
}

static inline void nkl_tx_flush_db(struct nkl_nic *priv,
                                   struct nkl_txq *txq, u32 win)
{
    u32 tail = txq->sq_tail;

    if (tail != txq->sq_tail_hw) {
        wmb();  /* descriptors visible before the doorbell */
        nkl_wr(priv, win + Q_SQ_TAIL, tail);
        txq->sq_tail_hw = tail;
    }
}

static inline void nkl_tx_commit(struct nkl_nic *priv,
                                 struct nkl_txq *txq, u32 win,
                                 struct netdev_queue *ndq,
                                 unsigned int bytes, u32 cursor)
{
    bool kick;

    WRITE_ONCE(txq->sq_tail, cursor);
    /* account the bytes before kicking the engine: a completion may run
     * on another CPU as soon as the doorbell lands */
    kick = __netdev_tx_sent_queue(ndq, bytes, netdev_xmit_more());
    if (kick ||
        (cursor - READ_ONCE(txq->cq_head)) >= NKL_RING - NKL_TX_MAX_SEG) {
        wmb();  /* descriptors visible before the doorbell */
        nkl_wr(priv, win + Q_SQ_TAIL, cursor);
        txq->sq_tail_hw = cursor;
    }

    /* Proactively stop the subqueue before the next packet can run out of
     * descriptors (avoiding NETDEV_TX_BUSY qdisc requeues). */
    if (unlikely((cursor - READ_ONCE(txq->cq_head)) >
                 NKL_RING - NKL_TX_MAX_SEG)) {
        netif_stop_subqueue(priv->ndev, txq - priv->txq);
        WRITE_ONCE(txq->ring_stopped, true);
        smp_mb();
        if (READ_ONCE(txq->sq_tail) - READ_ONCE(txq->cq_head) <=
            NKL_RING - NKL_TX_WAKE_THRESH) {
            WRITE_ONCE(txq->ring_stopped, false);
            netif_wake_subqueue(priv->ndev, txq - priv->txq);
        }
    }
}

static netdev_tx_t nkl_tx_gather(struct sk_buff *skb, struct net_device *ndev,
                                 struct nkl_txq *txq, u32 win)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    u32 cursor = txq->sq_tail;
    unsigned int used = 0;      /* descriptors written */
    unsigned int headlen, nr_frags, nseg, i;

    if (skb->ip_summed == CHECKSUM_PARTIAL && !nkl_tx_csum_hw(skb)) {
        /* Only offsets outside the descriptor ABI need software help.
         * Note skb_checksum_help() may linearize the skb, so compute
         * headlen/nr_frags/nseg afterwards. */
        if (skb_checksum_help(skb))
            return NETDEV_TX_BUSY;   /* caller falls back */
    }

    headlen = skb_headlen(skb);
    nr_frags = skb_shinfo(skb)->nr_frags;
    nseg = (headlen ? 1 : 0) + nr_frags;
    if (unlikely(!nseg || nseg > NKL_TX_MAX_SEG))
        return NETDEV_TX_BUSY;

    /* Map each physically contiguous piece directly: skb->data via
     * dma_map_single() and each paged frag via skb_frag_dma_map(). Hardware
     * slices every segment at 128B boundaries, so a contiguous piece that
     * crosses a 4 KiB boundary never violates AXI 4 KiB burst rules. */
    for (i = 0; i < nseg; i++) {
        u32 slot;
        unsigned int len;
        dma_addr_t dma;
        u8 map_type;
        bool last = (i + 1 == nseg);

        if (unlikely(!nkl_tx_room(txq, cursor)))
            goto abort;

        if (i == 0 && headlen) {
            len = headlen;
            dma = dma_map_single(priv->dev, skb->data, len, DMA_TO_DEVICE);
            map_type = NKL_TX_MAP_SINGLE;
        } else {
            unsigned int f = i - (headlen ? 1 : 0);
            const skb_frag_t *frag = &skb_shinfo(skb)->frags[f];

            len = skb_frag_size(frag);
            if (unlikely(!len))
                goto abort;
            dma = skb_frag_dma_map(priv->dev, frag, 0, len, DMA_TO_DEVICE);
            map_type = NKL_TX_MAP_PAGE;
        }

        if (dma_mapping_error(priv->dev, dma))
            goto abort;

        slot = cursor & (NKL_RING - 1);
        txq->seg_dma[slot] = dma;
        txq->seg_map_type[slot] = map_type;
        txq->seg_len[slot] = len;
        txq->seg_last[slot] = last;
        txq->skb[slot] = last ? skb : NULL;
        nkl_tx_desc(txq, cursor, dma, len, slot, !last, skb, i == 0);
        cursor++;
        used++;
    }

    nkl_tx_commit(priv, txq, win,
                  netdev_get_tx_queue(ndev, txq - priv->txq),
                  skb->len, cursor);
    return NETDEV_TX_OK;

abort:
    /* undo the descriptors already written and free their mappings */
    while (used) {
        u32 slot = (cursor - used) & (NKL_RING - 1);

        nkl_tx_unmap_slot(priv, txq, slot);
        txq->seg_len[slot] = 0;
        txq->seg_last[slot] = false;
        txq->skb[slot] = NULL;
        used--;
    }
    return NETDEV_TX_BUSY;   /* caller falls back to one bounce record */
}

/* ---- netdev ops ---- */

static netdev_tx_t nkl_start_xmit(struct sk_buff *skb,
                                  struct net_device *ndev)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    u32 qid = skb_get_queue_mapping(skb) % NKL_NTXQ;
    struct nkl_txq *txq = &priv->txq[qid];
    u32 win = TXW + qid * Q_STRIDE;
    u32 slot, cookie, tail;

    /* the rings are being rebuilt (nkl_recover): a submission racing the
     * REINIT would desync the engine cursors, so the frame is lost */
    if (unlikely(READ_ONCE(priv->recovering)))
        goto drop;

    if (unlikely(skb->len > NKL_BUF_SZ || !skb->len))
        goto drop;

    txq->tx_frames++;
    txq->tx_segs += (skb_headlen(skb) ? 1 : 0) + skb_shinfo(skb)->nr_frags;
    if (!skb_is_nonlinear(skb))
        txq->tx_linear++;
    if (((unsigned long)skb->data & 127) == 0)
        txq->tx_aligned++;

    /* gather: one descriptor per contiguous skb piece, mapped in place at
     * arbitrary 1-byte alignment (exact 1:1 descriptor bound). Tiny frames
     * (< tx_gather_min, default 256 B) stay on the single-descriptor bounce
     * copy to avoid per-packet dma_map/unmap overhead. */
    {
        unsigned int nseg = (skb_headlen(skb) ? 1 : 0) +
                            skb_shinfo(skb)->nr_frags;
        u32 room = NKL_RING - (READ_ONCE(txq->sq_tail) -
                               READ_ONCE(txq->cq_head));

        if (tx_gather && skb->len >= tx_gather_min &&
            !skb_has_frag_list(skb) && nseg >= 1 &&
            nseg <= NKL_TX_MAX_SEG && nseg <= room) {
            netdev_tx_t rc = nkl_tx_gather(skb, ndev, txq, win);

            if (rc == NETDEV_TX_OK)
                return rc;
            /* fall through to the single-record path */
        }
    }

    if (unlikely(READ_ONCE(txq->sq_tail) -
                 READ_ONCE(txq->cq_head) >= NKL_RING)) {
        nkl_tx_flush_db(priv, txq, win);
        netif_stop_subqueue(ndev, qid);
        WRITE_ONCE(txq->ring_stopped, true);
        /* re-check after the stop: a completion that raced the stop
         * would otherwise leave the queue stopped with room available.
         * Never drain the CQ here — the NAPI owns consumption. */
        smp_mb();
        if (READ_ONCE(txq->sq_tail) - READ_ONCE(txq->cq_head) < NKL_RING) {
            WRITE_ONCE(txq->ring_stopped, false);
            netif_wake_subqueue(ndev, qid);
        }
        return NETDEV_TX_BUSY;
    }

    slot = txq->sq_tail & (NKL_RING - 1);
    cookie = slot;
    /* Out-of-range checksum offsets cannot be represented in the SQ ABI;
     * finalize those rare skbs before taking the bounce copy. In-range
     * CHECKSUM_PARTIAL skbs stay untouched for hardware offload. */
    if (skb->ip_summed == CHECKSUM_PARTIAL && !nkl_tx_csum_hw(skb) &&
        unlikely(skb_checksum_help(skb)))
        goto drop;

    /* NETIF_F_SG (needed for software GSO) means skbs may be
     * nonlinear: gather-copy frags into the bounce slot. Segments the
     * GSO engine hands us are <= MTU, so the slot always fits. */
    if (unlikely(skb_copy_bits(skb, 0, txq->bufs[slot].va, skb->len))) {
        nkl_tx_flush_db(priv, txq, win);
        dev_kfree_skb_any(skb);
        txq->dropped++;
        return NETDEV_TX_OK;
    }

    txq->skb[slot] = skb;
    txq->seg_dma[slot] = 0;
    txq->seg_map_type[slot] = NKL_TX_MAP_NONE;
    txq->seg_len[slot] = skb->len;
    txq->seg_last[slot] = true;

    nkl_tx_desc(txq, txq->sq_tail, txq->bufs[slot].dma, skb->len, cookie,
                false, skb, true);
    tail = txq->sq_tail + 1;
    /* clean the slot to PoC so the PL read sees it */
    nkl_buf_sync_dev(priv, &txq->bufs[slot], skb->len);
    nkl_tx_commit(priv, txq, win, netdev_get_tx_queue(ndev, qid),
                  skb->len, tail);
    return NETDEV_TX_OK;

drop:
    nkl_tx_flush_db(priv, txq, win);
    dev_kfree_skb_any(skb);
    txq->dropped++;
    return NETDEV_TX_OK;
}

/* Bring up macphy10_top through its AXI-Lite CDC window (0xE000). The
 * asset's GT registers reset to 0, so KR260 gearbox bit-order and analog
 * defaults must be written before enabling the MAC. */
static int nkl_macphy_cfg(struct nkl_nic *priv, u32 mac_ctrl)
{
    int i;
    u32 st = 0;

    nkl_wr(priv, MACPHY + SERDES_CTRL, NKL_SERDES_CTRL_DEF);
    nkl_wr(priv, MACPHY + GT_ANALOG,   NKL_GT_ANALOG_DEF);
    for (i = 0; i < 1000; i++) {
        st = nkl_rd(priv, MACPHY + GT_STATUS);
        if ((st & 0x1f) == 0x1f)
            break;
        usleep_range(100, 200);
    }
    if ((st & 0x1f) != 0x1f)
        dev_warn(priv->dev, "GT_STATUS=0x%08x before MAC enable\n", st);
    nkl_wr(priv, MACPHY + MAC_CTRL, mac_ctrl);
    return 0;
}

static int nkl_macphy_init(struct nkl_nic *priv)
{
    return nkl_macphy_cfg(priv, 0x3);
}

static int nkl_wait_link(struct nkl_nic *priv)
{
    int i;

    for (i = 0; i < 1000; i++) {
        if (nkl_rd(priv, NICW + NIC_STATUS) & 0x20)
            return 0;
        usleep_range(100, 200);
    }
    return -ETIMEDOUT;
}

/* The PL has no link-change interrupt; macphy10_top's debounced link_up
 * is 2FF-synced into NIC_STATUS[5], so a 1 s delayed work is a faithful,
 * cheap carrier source — same pattern as NICs without a PHY IRQ. */
#define NKL_LINK_POLL_MS 1000

/* ---- queue-pair recovery ----
 *
 * What a wedge looks like: the SQ engine halts a queue on a fetch error
 * (sticky err bit 25, "device-reset-level event" in the asset contract)
 * and the queue stays halted until a qctl REINIT. Nothing in the datapath
 * raises an interrupt for that, so the symptoms are silent: TX
 * descriptors never complete, RX stops delivering.
 *
 * What the engines guarantee (assets/pcie-{sq,cq}-engine):
 *  - REINIT (qctl op 0) clears the queue's head, in-flight flag, halt and
 *    arm state. It does NOT clear the sticky error row, and it does NOT
 *    touch the mover, the record FIFO, ebuf/ibuf or the driver's cursors.
 *  - SQ: a REINIT is only processed once no fetch is in flight or
 *    draining, and records already in the record FIFO survive it.
 *  - CQ: records accepted but not yet written at REINIT are LOST, so the
 *    CQ must be drained BEFORE the REINIT.
 *  - ebuf: a frame closed with err on its final beat is poisoned — blocks
 *    go back to the pool and it never reaches tx_axis. The mover closes
 *    errored frames that way, so ebuf needs no draining.
 *  - ibuf: blocks only return to the pool on the final streamed beat of a
 *    destructive read, so a mover stuck mid-frame leaks blocks and the
 *    RX admission gate eventually drops everything. ibuf must be read out
 *    until free_count is back to NUM_BLOCKS.
 *
 * Ordering, and why: host quiesce -> stop traffic -> drain CQ -> REINIT ->
 * reprogram (bases, cursors, WB) -> zero the host-side CQ shadow -> ARM ->
 * absorb what the mover still owes -> drain ibuf -> restart.
 *
 * TX is only recovered when its drain completes: descriptors the engine
 * never fetched may still be read by the mover after a REINIT, and their
 * bounce buffers are the same slots the new generation would reuse, which
 * can put a truncated frame on the wire. In that case TX stays halted and
 * the interface needs a bitstream reload; RX is still recovered because
 * its buffers are quarantined instead of reused. */

/* Send one QCTL command and wait for the mailbox to drain.
 *
 * QCTL is a one-slot mailbox per pair, broadcast to the SQ and CQ engines.
 * RESET is held inside an engine until its drain guard passes (the engine
 * mailbox stays occupied meanwhile), so the wrapper's BUSY bit stays set
 * until both engines have consumed the command. Because that engine
 * mailbox is single-slot, a following ENABLE cannot be captured until
 * RESET has actually been taken: waiting on BUSY after ENABLE is the
 * RESET -> ENABLE ordering point.
 *
 * A command that never drains must NOT be followed by reprogramming: the
 * engine would still be running on the old ring while the driver moved
 * its cursors. */
static bool nkl_qctl(struct nkl_nic *priv, u32 win, u32 op)
{
    int i;

    nkl_wr(priv, win + Q_CTL, op);
    for (i = 0; i < qctl_timeout_us; i++) {
        if (!(nkl_rd(priv, win + Q_STAT) & QCTL_STAT_BUSY))
            return true;
        udelay(1);
    }
    dev_warn(priv->dev, "qctl op %u on window 0x%x still pending after "
                        "%u us\n", op, win, qctl_timeout_us);
    return false;
}

/* A REINIT clears the queue's fetch head and published tail, but the
 * host-visible sq_head/cq_tail rows are lagging diagnostics that only
 * update on a retire event, so they are NOT a usable "REINIT landed"
 * check. The mailbox bit is: the engine's own mailbox stays occupied
 * while a REINIT waits for its guard, so QCTL_STAT.qc_vld going low is
 * what "the engine processed it" looks like. */




static void nkl_prog_txq(struct nkl_nic *priv, int q)
{
    struct nkl_txq *txq = &priv->txq[q];
    u32 win = TXW + q * Q_STRIDE;

    nkl_wr(priv, win + Q_SQ_BASE_LO,  lower_32_bits(txq->sq_dma));
    nkl_wr(priv, win + Q_SQ_BASE_HI,  upper_32_bits(txq->sq_dma));
    nkl_wr(priv, win + Q_SQ_TAIL,     txq->sq_tail);
    txq->sq_tail_hw = txq->sq_tail;
    nkl_wr(priv, win + Q_CQ_BASE_LO,  lower_32_bits(txq->cq_dma));
    nkl_wr(priv, win + Q_CQ_BASE_HI,  upper_32_bits(txq->cq_dma));
    nkl_wr(priv, win + Q_CQ_HEAD,     txq->cq_head);
    nkl_wr(priv, win + Q_CQ_WB_LO,    lower_32_bits(txq->cq_shadow_dma));
    nkl_wr(priv, win + Q_CQ_WB_HI,    upper_32_bits(txq->cq_shadow_dma));
    /* REINIT cleared the engine's published tail but not the host-side
     * shadow word; the driver uses it as the consumption bound, so a
     * stale value would make it read records that are not there. */
    WRITE_ONCE(*txq->cq_shadow, 0);
}

static void nkl_prog_rxq(struct nkl_nic *priv, int q)
{
    struct nkl_rxq *rxq = &priv->rxq[q];
    u32 win = RXW + q * Q_STRIDE;

    nkl_wr(priv, win + Q_SQ_BASE_LO,  lower_32_bits(rxq->sq_dma));
    nkl_wr(priv, win + Q_SQ_BASE_HI,  upper_32_bits(rxq->sq_dma));
    nkl_wr(priv, win + Q_SQ_TAIL,     rxq->sq_tail);
    nkl_wr(priv, win + Q_CQ_BASE_LO,  lower_32_bits(rxq->cq_dma));
    nkl_wr(priv, win + Q_CQ_BASE_HI,  upper_32_bits(rxq->cq_dma));
    nkl_wr(priv, win + Q_CQ_HEAD,     rxq->cq_head);
    nkl_wr(priv, win + Q_CQ_WB_LO,    lower_32_bits(rxq->cq_shadow_dma));
    nkl_wr(priv, win + Q_CQ_WB_HI,    upper_32_bits(rxq->cq_shadow_dma));
    WRITE_ONCE(*rxq->cq_shadow, 0);   /* see nkl_prog_txq */
}

/* Phase 0: no host-side traffic, no interrupts, no NAPI, no link poll. */
static void nkl_recover_quiesce(struct nkl_nic *priv)
{
    int q;

    WRITE_ONCE(priv->recovering, true);
    netif_tx_stop_all_queues(priv->ndev);
    cancel_delayed_work_sync(&priv->link_work);
    for (q = 0; q < NKL_NTXQ; q++) {
        disable_irq(priv->txq[q].irq);
        napi_disable(&priv->txq[q].napi);
    }
    for (q = 0; q < NKL_NRXQ; q++) {
        disable_irq(priv->rxq[q].irq);
        napi_disable(&priv->rxq[q].napi);
    }
}

/* Phase 1+2+3 for TX. Returns false when a queue still has descriptors
 * the engine never completed: TX is then left exactly as it is (halted,
 * queues stopped) because a REINIT could put a truncated frame on the
 * wire. */
static bool nkl_recover_tx(struct nkl_nic *priv)
{
    int q, i;

    for (q = 0; q < NKL_NTXQ; q++) {
        struct nkl_txq *txq = &priv->txq[q];

        nkl_tx_flush_db(priv, txq, TXW + q * Q_STRIDE);
        for (i = 0; i < 10000 && txq->cq_head != txq->sq_tail; i++) {
            nkl_tx_complete(txq, 0);
            udelay(10);
        }
        if (txq->cq_head != txq->sq_tail) {
            dev_warn(priv->dev,
                     "recover: txq%d %u descriptors never completed; "
                     "TX left halted (needs bitstream reload)\n",
                     q, txq->sq_tail - txq->cq_head);
            return false;
        }
    }

    for (q = 0; q < NKL_NTXQ; q++) {
        struct nkl_txq *txq = &priv->txq[q];
        u32 win = TXW + q * Q_STRIDE;

        if (!nkl_qctl(priv, win, NKL_QCTL_RESET)) {
            dev_warn(priv->dev, "recover: txq%d REINIT did not land; "
                                "TX left halted\n", q);
            return false;
        }
        txq->sq_tail = 0;
        txq->sq_tail_hw = 0;
        txq->cq_head = 0;
        txq->ring_stopped = false;
        netdev_tx_reset_queue(netdev_get_tx_queue(priv->ndev, q));
        nkl_prog_txq(priv, q);
        for (i = 0; i < NKL_RING; i++) {
            nkl_tx_unmap_slot(priv, txq, i);
            txq->seg_len[i] = 0;
            txq->seg_last[i] = false;
            if (txq->skb[i]) {
                dev_kfree_skb_any(txq->skb[i]);
                txq->skb[i] = NULL;
            }
        }
        if (!nkl_qctl(priv, win, NKL_QCTL_ENABLE)) {
            dev_warn(priv->dev, "recover: txq%d ARM did not land; "
                                "TX left halted\n", q);
            return false;
        }
        txq->stall_cq_head = 0;
        txq->stall_jiffies = jiffies;
    }
    return true;
}

/* Phase 1+2+3+4 for RX. A queue whose qctl never lands is left alone and
 * counted dead: with steering off the PL only completes on queues that
 * hold free buffers, so the survivors keep carrying the traffic. */
/* REINIT every RX queue and rebuild its ring. Only legal on a drained pair
 * (see nkl_pause / nkl_recover_rx): the engine's REINIT guard needs the
 * fetch pipeline idle. `quarantine` keeps the old buffers out of the pool
 * because the mover may still hold a descriptor for them; a plain re-arm
 * after a clean pause reuses them instead. Returns the number of queues
 * that did not come back. */
static int nkl_rx_rearm(struct nkl_nic *priv, bool quarantine)
{
    int q, i, dead = 0;

    for (q = 0; q < NKL_NRXQ; q++) {
        struct nkl_rxq *rxq = &priv->rxq[q];
        u32 win = RXW + q * Q_STRIDE;
        int missing = 0, attempt;

        if (!nkl_qctl(priv, win, NKL_QCTL_RESET)) {
            /* still armed with its FIFO already sunk: it keeps working
             * with a smaller prefetch pool, but the pair is not fully
             * recovered */
            dev_warn(priv->dev, "rearm: rxq%d REINIT did not land\n", q);
            dead++;
            continue;
        }

        if (quarantine) {
            /* A quarantine from an earlier recovery can go back now: this
             * re-arm starts from a drained pair with an idle mover, so
             * nothing can still be writing into that generation. Without
             * this a second recovery would refuse to run. */
            for (i = 0; i < NKL_RX_RING; i++) {
                if (rxq->qpages[i]) {
                    page_pool_put_full_page(rxq->qpages[i]->pp,
                                            rxq->qpages[i], false);
                    rxq->qpages[i] = NULL;
                }
            }
            for (i = 0; i < NKL_RX_RING; i++) {
                rxq->qpages[i] = rxq->pages[i];
                rxq->pages[i] = NULL;
            }
            rxq->qpending = true;
        }
        rxq->gen = (rxq->gen + 1) & 0x7fff;
        if (!rxq->gen)
            rxq->gen = 1;

        rxq->sq_tail = 0;
        rxq->cq_head = 0;
        nkl_prog_rxq(priv, q);

        for (i = 0; i < NKL_RX_RING; i++)
            if (!nkl_rx_post_owned(rxq, i))
                missing++;
        wmb();                          /* descriptors before the doorbell */
        nkl_wr(priv, win + Q_SQ_TAIL, rxq->sq_tail);

        for (attempt = 0; attempt < 3; attempt++) {
            if (nkl_qctl(priv, win, NKL_QCTL_ENABLE))
                break;
            udelay(1000);
        }
        if (attempt == 3) {
            dev_warn(priv->dev, "rearm: rxq%d ARM did not land; "
                                "queue is disarmed\n", q);
            dead++;
            continue;
        }
        rxq->stall_cq_head = 0;
        rxq->stall_jiffies = jiffies;

        if (missing)
            dev_warn(priv->dev,
                     "rearm: rxq%d posted %d/%d buffers (pool short)\n",
                     q, NKL_RX_RING - missing, NKL_RX_RING);
    }
    return dead;
}

static int nkl_recover_rx(struct nkl_nic *priv)
{
    int i, dead;

    /* The RX REINIT guard ("no fetch in flight or draining") can only be
     * satisfied once the SQ record stream has been drained, and the mover
     * only consumes records when frames arrive — which is why an in-place
     * RX REINIT never landed on an idle link. Pausing drains it without
     * ingress: stop new frames, let the mover finish the one it has, then
     * sink the stream and wait for `drained`. */
    nkl_wr(priv, NICW + NIC_PAUSE_CTRL, PAUSE_PHV_RX);
    for (i = 0; i < NKL_PAUSE_TIMEOUT_US; i += 100) {
        if (!(nkl_rd(priv, NICW + NIC_PAUSE_STAT) & PAUSE_RX_BUSY))
            break;
        udelay(100);
    }
    if (i >= NKL_PAUSE_TIMEOUT_US)
        goto not_quiesced;

    nkl_wr(priv, NICW + NIC_PAUSE_CTRL, PAUSE_PHV_RX | PAUSE_SINK_RX);
    for (i = 0; i < NKL_PAUSE_TIMEOUT_US; i += 100) {
        if (nkl_rd(priv, NICW + NIC_PAUSE_STAT) & PAUSE_RX_DRAINED)
            break;
        udelay(100);
    }
    if (i >= NKL_PAUSE_TIMEOUT_US)
        goto not_quiesced;

    /* Drained is not enough: the mover may still be holding records it
     * fetched and has not consumed. On an idle link no frame comes to
     * consume them, so this waits out and the pair is left untouched
     * rather than re-armed under stale records — which is what wedged RX
     * before (rings drained, no completions, rx_busy stuck). */
    for (i = 0; i < NKL_PAUSE_TIMEOUT_US; i += 100) {
        if (nkl_rd(priv, NICW + NIC_PAUSE_STAT) & PAUSE_RX_IDLE)
            break;
        udelay(100);
    }
    if (i >= NKL_PAUSE_TIMEOUT_US)
        goto not_quiesced;

    dead = nkl_rx_rearm(priv, true);
    nkl_wr(priv, NICW + NIC_PAUSE_CTRL, 0);
    return dead;

not_quiesced:
    nkl_wr(priv, NICW + NIC_PAUSE_CTRL, 0);
    priv->recover_dirty = true;
    dev_warn(priv->dev, "recover: RX never quiesced (mover busy or still "
                        "holding records); pair left untouched\n");
    return NKL_NRXQ;
}

/* Undo nkl_recover_quiesce without touching the datapath: the link stays up
 * across a pause, so MAC_CTRL (0xE040) must not be rewritten here. */
static void nkl_host_resume(struct nkl_nic *priv)
{
    int q;

    for (q = 0; q < NKL_NRXQ; q++) {
        napi_enable(&priv->rxq[q].napi);
        enable_irq(priv->rxq[q].irq);
    }
    for (q = 0; q < NKL_NTXQ; q++) {
        napi_enable(&priv->txq[q].napi);
        enable_irq(priv->txq[q].irq);
    }
    netif_tx_start_all_queues(priv->ndev);
    WRITE_ONCE(priv->recovering, false);
    schedule_delayed_work(&priv->link_work,
                          msecs_to_jiffies(NKL_LINK_POLL_MS));
}

/* Bring the host rings to a stop: no new submissions, no interrupts, no
 * NAPI, and the PL issues no DMA into host memory. Order matters — stop new
 * RX frames first, let the RX mover finish the frame it has, and only then
 * sink the SQ record stream; sinking early stalls the mover mid-frame and
 * the resumed frame gets spliced across two buffers. TX needs no sink: its
 * mover consumes every descriptor it was handed, so waiting for the
 * completions is enough. */
static int nkl_pause(struct nkl_nic *priv)
{
    struct net_device *ndev = priv->ndev;
    int i, q;

    if (priv->paused || !netif_running(ndev))
        return 0;

    nkl_recover_quiesce(priv);

    nkl_wr(priv, NICW + NIC_PAUSE_CTRL, PAUSE_PHV_RX);
    for (i = 0; i < NKL_PAUSE_TIMEOUT_US; i += 100) {
        if (!(nkl_rd(priv, NICW + NIC_PAUSE_STAT) & PAUSE_RX_BUSY))
            break;
        udelay(100);
    }
    if (i >= NKL_PAUSE_TIMEOUT_US)
        goto fail;

    nkl_wr(priv, NICW + NIC_PAUSE_CTRL, PAUSE_PHV_RX | PAUSE_SINK_RX);

    for (q = 0; q < NKL_NTXQ; q++)
        nkl_tx_flush_db(priv, &priv->txq[q], TXW + q * Q_STRIDE);

    for (i = 0; i < NKL_PAUSE_TIMEOUT_US; i += 100) {
        bool busy = false;

        for (q = 0; q < NKL_NTXQ; q++) {
            nkl_tx_complete(&priv->txq[q], 0);
            if (priv->txq[q].cq_head != priv->txq[q].sq_tail)
                busy = true;
        }
        if (!busy && !(nkl_rd(priv, NICW + NIC_PAUSE_STAT) & PAUSE_TX_BUSY))
            break;
        udelay(100);
    }
    if (i >= NKL_PAUSE_TIMEOUT_US)
        goto fail;

    for (i = 0; i < NKL_PAUSE_TIMEOUT_US; i += 100) {
        u32 st = nkl_rd(priv, NICW + NIC_PAUSE_STAT);

        if ((st & (PAUSE_TX_DRAINED | PAUSE_RX_DRAINED)) ==
            (PAUSE_TX_DRAINED | PAUSE_RX_DRAINED))
            break;
        udelay(100);
    }
    if (i >= NKL_PAUSE_TIMEOUT_US)
        goto fail;

    priv->paused = true;
    priv->pause_sink_rx = nkl_rd(priv, NICW + NIC_SINK_CNT_RX);
    netdev_info(ndev, "paused: rx sink=%u tx sink=%u\n",
                priv->pause_sink_rx, nkl_rd(priv, NICW + NIC_SINK_CNT_TX));
    return 0;

fail:
    nkl_wr(priv, NICW + NIC_PAUSE_CTRL, 0);
    nkl_host_resume(priv);
    netdev_err(ndev, "pause failed: the NIC is still moving data\n");
    return -EBUSY;
}

static int nkl_resume(struct nkl_nic *priv)
{
    u32 sunk;
    int dead = 0;

    if (!priv->paused)
        return 0;

    /* The pause always empties the RX rings: the sink keeps the fetch
     * pipeline fed until sq_head catches sq_tail, which is exactly what
     * `drained` reports. So the rings must be rebuilt before traffic can
     * flow again — unconditionally, not on a sink-count delta (the drain
     * happens *during* the pause, so the delta at resume time is zero). */
    dead = nkl_rx_rearm(priv, false);

    nkl_wr(priv, NICW + NIC_PAUSE_CTRL, 0);
    priv->paused = false;
    nkl_host_resume(priv);

    /* The TX watchdog timestamp went stale while the queues were stopped on
     * purpose, and dev_watchdog() may already have queued one more expiry
     * for this queue: re-arm it here, otherwise that expiry lands after
     * paused=0 and schedules a recovery on a perfectly healthy link
     * (measured: recover_count 0 -> 1 over five pause/resume cycles). */
    netif_trans_update(priv->ndev);

    sunk = nkl_rd(priv, NICW + NIC_SINK_CNT_RX);
    if (dead)
        netdev_err(priv->ndev, "resumed with %d RX queues down; a bitstream "
                               "reload is needed\n", dead);
    else
        netdev_info(priv->ndev, "resumed: RX re-armed (sink total %u)\n",
                    sunk);
    return dead ? -EIO : 0;
}

/* Phase 6. MAC_CTRL is cleared for the duration of a recovery (no new
 * frames, so the movers stop consuming descriptors) and restored here. */
static void nkl_recover_restore(struct nkl_nic *priv, bool tx_ok)
{
    struct net_device *ndev = priv->ndev;
    int q;

    nkl_rss_apply(priv);
    nkl_macphy_cfg(priv, tx_ok ? 0x3 : 0x2);
    if (nkl_wait_link(priv))
        dev_warn(priv->dev, "recover: link did not come back\n");

    if (tx_ok) {
        nkl_host_resume(priv);
    } else {
        /* RX only: TX stays halted with its queues stopped */
        for (q = 0; q < NKL_NRXQ; q++) {
            napi_enable(&priv->rxq[q].napi);
            enable_irq(priv->rxq[q].irq);
        }
        WRITE_ONCE(priv->recovering, false);
        schedule_delayed_work(&priv->link_work,
                              msecs_to_jiffies(NKL_LINK_POLL_MS));
    }

    if (nkl_rd(priv, NICW + NIC_STATUS) & (1 << 5))
        netif_carrier_on(ndev);
    else
        netif_carrier_off(ndev);
}

static void nkl_recover(struct nkl_nic *priv, enum nkl_recover_reason why)
{
    struct net_device *ndev = priv->ndev;
    bool tx_ok;
    int rx_dead;

    if (!netif_running(ndev)) {
        netdev_info(ndev, "recover: interface is down, nothing to do\n");
        return;
    }
    if (priv->needs_reload) {
        netdev_err(ndev, "recover: a bitstream reload is already "
                         "required; not retrying\n");
        return;
    }
    if (priv->recover_count >= NKL_RECOVER_MAX) {
        priv->needs_reload = true;
        netdev_err(ndev, "recover: %u attempts used; reload the app "
                         "(xmutil unloadapp/loadapp) then insmod\n",
                   priv->recover_count);
        return;
    }
    priv->sq_err_rx = nkl_rd(priv, NICW + NIC_SQERR_RX);
    priv->sq_err_tx = nkl_rd(priv, NICW + NIC_SQERR_TX);
    priv->dma_err = nkl_rd(priv, NICW + NIC_DMA_ERR);

    /* An RX queue engine that halted on a fetch error cannot be brought
     * back in place on this bitstream (see rx_recover): do not touch
     * anything, just say what has to happen. */
    if (!rx_recover &&
        (why == NKL_REC_RX_STALL || (priv->sq_err_rx & SQ_ERR_FETCH))) {
        priv->recover_count++;
        priv->recover_reason = why;
        priv->last_recover = jiffies;
        priv->needs_reload = true;
        netdev_err(ndev, "recover: RX queue engine halted "
                         "(sq_err_rx=0x%08x, reason=%d); in-place RX "
                         "recovery is disabled, reload the app "
                         "(xmutil unloadapp/loadapp) then insmod\n",
                   priv->sq_err_rx, why);
        return;
    }

    priv->recover_count++;
    priv->recover_reason = why;
    priv->recover_dirty = false;
    priv->last_recover = jiffies;
    netdev_warn(ndev, "recover #%u reason=%d sq_err rx=0x%08x tx=0x%08x "
                      "dma_err=0x%x\n",
                priv->recover_count, why, priv->sq_err_rx,
                priv->sq_err_tx, priv->dma_err);

    nkl_recover_quiesce(priv);
    nkl_wr(priv, MACPHY + MAC_CTRL, 0x0);   /* no new frames either way */

    tx_ok = nkl_recover_tx(priv);
    rx_dead = 0;
    if (rx_recover)
        rx_dead = nkl_recover_rx(priv);

    priv->tx_degraded = !tx_ok;
    if (!tx_ok || rx_dead)
        priv->needs_reload = true;
    nkl_recover_restore(priv, tx_ok);

    netdev_warn(ndev, "recover #%u done: tx=%s rx_dead=%d ibuf_free=%u "
                      "dirty=%d needs_reload=%d\n",
                priv->recover_count, tx_ok ? "ok" : "halted", rx_dead,
                nkl_rd(priv, NICW + NIC_IBUF_FREE), priv->recover_dirty,
                priv->needs_reload);
}

/* Callable from atomic context (watchdog, link poll): the work item
 * serializes itself and takes rtnl. */
static void nkl_trigger_recover(struct nkl_nic *priv,
                                enum nkl_recover_reason why)
{
    if (priv->recover_pending || priv->needs_reload)
        return;
    if (time_before(jiffies, priv->last_recover +
                    msecs_to_jiffies(NKL_RECOVER_COOLDOWN_MS)))
        return;
    priv->pending_reason = why;
    priv->recover_pending = true;
    schedule_work(&priv->reset_work);
}

static void nkl_reset_work(struct work_struct *work)
{
    struct nkl_nic *priv = container_of(work, struct nkl_nic, reset_work);
    enum nkl_recover_reason why = priv->pending_reason;

    rtnl_lock();
    priv->recover_pending = false;
    nkl_recover(priv, why);
    rtnl_unlock();
}

static void nkl_tx_timeout(struct net_device *ndev, unsigned int txqueue)
{
    struct nkl_nic *priv = netdev_priv(ndev);

    /* the watchdog keeps firing while the rings are being rebuilt */
    if (READ_ONCE(priv->recovering))
        return;

    /* A paused interface is not a stuck one: the queues are stopped on
     * purpose and the outstanding BQL bytes cannot complete until resume,
     * so the watchdog fires with a stale timestamp (measured: 1333 ms into
     * a manual pause). Re-arm instead of scheduling a recovery — an
     * in-place RX recovery on an idle link is exactly the wedge that
     * rx_recover=1 guards against. */
    if (READ_ONCE(priv->paused)) {
        netif_trans_update(ndev);
        return;
    }

    netdev_warn(ndev, "tx timeout on queue %u\n", txqueue);
    nkl_trigger_recover(priv, NKL_REC_TX_TIMEOUT);
}

/* manual pause/resume: `echo 1 > .../parameters/pause` (0 resumes) */
static int nkl_pause_param_set(const char *val, const struct kernel_param *kp)
{
    struct nkl_nic *priv = nkl_global;
    int ret;

    if (!priv)
        return -ENODEV;
    rtnl_lock();
    if (val && val[0] == '0')
        ret = nkl_resume(priv);
    else
        ret = nkl_pause(priv);
    rtnl_unlock();
    return ret;
}

static const struct kernel_param_ops nkl_pause_param_ops = {
    .set = nkl_pause_param_set,
};
module_param_cb(pause, &nkl_pause_param_ops, NULL, 0200);
MODULE_PARM_DESC(pause, "write 1 to quiesce the host rings, 0 to resume");

/* Suspend must leave the PL unable to touch host memory; if the rings
 * cannot be quiesced, refuse the suspend instead of pretending. */
static int nkl_pm_suspend(struct device *dev)
{
    struct nkl_nic *priv = dev_get_drvdata(dev);
    int ret;

    if (!netif_running(priv->ndev))
        return 0;
    ret = nkl_pause(priv);
    if (ret)
        dev_err(dev, "suspend refused: the NIC would keep DMA-ing\n");
    return ret;
}

static int nkl_pm_resume(struct device *dev)
{
    struct nkl_nic *priv = dev_get_drvdata(dev);

    if (nkl_rd(priv, NICW + NIC_MAGIC_OFF) != NIC_MAGIC) {
        priv->needs_reload = true;
        dev_err(dev, "resume: PL magic gone; reload the app (xmutil)\n");
        return -ENODEV;
    }
    return nkl_resume(priv);
}

static DEFINE_SIMPLE_DEV_PM_OPS(nkl_pm_ops, nkl_pm_suspend, nkl_pm_resume);

/* manual trigger: `echo 1 > /sys/module/nkl_nic/parameters/recover` */
static int nkl_recover_param_set(const char *val, const struct kernel_param *kp)
{
    if (!nkl_global)
        return -ENODEV;
    nkl_trigger_recover(nkl_global, NKL_REC_MANUAL);
    return 0;
}

static const struct kernel_param_ops nkl_recover_param_ops = {
    .set = nkl_recover_param_set,
};
module_param_cb(recover, &nkl_recover_param_ops, NULL, 0200);
MODULE_PARM_DESC(recover, "write to trigger a queue-pair recovery");

static void nkl_link_work(struct work_struct *work)
{
	if (debug) {
		struct nkl_nic *priv = container_of(to_delayed_work(work),
						    struct nkl_nic, link_work);
		int q;

		pr_info("nkl: SQERR rx=0x%08x tx=0x%08x dma_err=%d\n",
			nkl_rd(priv, NICW + NIC_SQERR_RX), nkl_rd(priv, NICW + NIC_SQERR_TX),
			!!(nkl_rd(priv, NICW + NIC_DMA_ERR) & 1));
		pr_info("nkl: STEER_CTRL=0x%x EXT0=0x%x EXT0MASK=0x%x\n",
			nkl_rd(priv, NICW + NIC_STEER_CTRL), nkl_rd(priv, NICW + NIC_EX_OFF(0)),
			nkl_rd(priv, NICW + NIC_EX_MASK(0)));
		for (q = 0; q < NKL_NRXQ; q++) {
			u32 win = RXW + q * Q_STRIDE;

			pr_info("nkl: rxq%d TAIL=%u HEAD=%u\n", q,
				nkl_rd(priv, win + Q_SQ_TAIL),
				nkl_rd(priv, win + Q_SQ_HEAD));
		}
	}

    struct nkl_nic *priv = container_of(to_delayed_work(work),
                                        struct nkl_nic, link_work);
    struct net_device *ndev = priv->ndev;
    bool up;

    /* Guard against a full PMA/tx_clk reset clearing the macphy10_top
     * register shell (bit-order, analog tuning, and MAC enable). */
    if (!READ_ONCE(priv->recovering) && netif_running(ndev)) {
        u32 want_mac = priv->tx_degraded ? 0x2 : 0x3;
        u32 sc = nkl_rd(priv, MACPHY + SERDES_CTRL);
        u32 ga = nkl_rd(priv, MACPHY + GT_ANALOG);
        u32 mc = nkl_rd(priv, MACPHY + MAC_CTRL);

        if (sc != NKL_SERDES_CTRL_DEF || ga != NKL_GT_ANALOG_DEF ||
            (mc & want_mac) != want_mac) {
            dev_warn_ratelimited(priv->dev,
                                 "macphy config lost (serdes=0x%08x "
                                 "analog=0x%08x mac_ctrl=0x%08x); "
                                 "reinitializing\n",
                                 sc, ga, mc);
            nkl_macphy_cfg(priv, want_mac);
        }
    }

    up = !!(nkl_rd(priv, NICW + NIC_STATUS) & (1 << 5));

    if (up && !netif_carrier_ok(ndev)) {
        netif_carrier_on(ndev);
        netdev_info(ndev, "link up\n");
    } else if (!up && netif_carrier_ok(ndev)) {
        netif_carrier_off(ndev);
        netdev_info(ndev, "link down\n");
    }

    /* ---- health poll: sticky engine error rows + no-progress watchdogs.
     * Nothing in the datapath interrupts on a halted queue, so this 1 s
     * poll (plus ndo_tx_timeout) is the only detector. ---- */
    {
        u32 rx_err = nkl_rd(priv, NICW + NIC_SQERR_RX);
        u32 tx_err = nkl_rd(priv, NICW + NIC_SQERR_TX);
        u32 d_err = nkl_rd(priv, NICW + NIC_DMA_ERR);
        u32 free = nkl_rd(priv, NICW + NIC_IBUF_FREE);
        int q;

        if (!priv->ibuf_min_init || free < priv->ibuf_free_min) {
            priv->ibuf_free_min = free;
            priv->ibuf_min_init = true;
        }

        /* err_hold_q survives REINIT, so only a newly set bit is evidence
         * of a new event */
        if (((rx_err & ~priv->sq_err_rx) | (tx_err & ~priv->sq_err_tx)) &
            (SQ_ERR_FETCH | SQ_ERR_QCTL_OOR))
            nkl_trigger_recover(priv, NKL_REC_SQ_ERR);
        if ((d_err & 1) && !(priv->dma_err & 1))
            nkl_trigger_recover(priv, NKL_REC_DMA_ERR);
        priv->sq_err_rx = rx_err;
        priv->sq_err_tx = tx_err;
        priv->dma_err = d_err;

        if (netif_carrier_ok(ndev)) {
            bool rx_idle = true;

            for (q = 0; q < NKL_NTXQ; q++) {
                struct nkl_txq *txq = &priv->txq[q];
                u32 head = READ_ONCE(txq->cq_head);

                if (head != txq->stall_cq_head) {
                    txq->stall_cq_head = head;
                    txq->stall_jiffies = jiffies;
                } else if (READ_ONCE(txq->sq_tail) != head &&
                           time_after(jiffies, txq->stall_jiffies +
                                      msecs_to_jiffies(NKL_TX_STALL_MS))) {
                    netdev_warn(ndev, "txq%d stalled: %u outstanding, "
                                      "head %u\n", q,
                                READ_ONCE(txq->sq_tail) - head, head);
                    nkl_trigger_recover(priv, NKL_REC_TX_STALL);
                }
            }

            for (q = 0; q < NKL_NRXQ; q++) {
                struct nkl_rxq *rxq = &priv->rxq[q];
                u32 head = READ_ONCE(rxq->cq_head);

                if (head != rxq->stall_cq_head) {
                    rxq->stall_cq_head = head;
                    rxq->stall_jiffies = jiffies;
                    rx_idle = false;
                }
            }
            /* an idle link never advances a completion head, so RX only
             * counts as stalled while ibuf is filling up */
            if (rx_idle && free < NKL_IBUF_BLOCKS / 2) {
                for (q = 0; q < NKL_NRXQ; q++) {
                    if (time_after(jiffies, priv->rxq[q].stall_jiffies +
                                   msecs_to_jiffies(NKL_RX_STALL_MS))) {
                        netdev_warn(ndev, "rx stalled: ibuf_free=%u\n",
                                    free);
                        nkl_trigger_recover(priv, NKL_REC_RX_STALL);
                        break;
                    }
                }
            }
        }
    }

    schedule_delayed_work(&priv->link_work,
                          msecs_to_jiffies(NKL_LINK_POLL_MS));
}

static u32 nkl_rss_mask4(u32 mask)
{
    return (!!(mask & RXH_IP_SRC)) |
           (!!(mask & RXH_IP_DST) << 1) |
           (!!(mask & RXH_L4_B_0_1) << 2) |
           (!!(mask & RXH_L4_B_2_3) << 3);
}

static void nkl_rss_apply(struct nkl_nic *priv)
{
    u32 ctrl = 0;
    bool any = false;
    int i;

    for (i = 0; i < NKL_RSS_TYPES; i++) {
        u32 mask = nkl_rss_mask4(priv->rss_mask[i]);

        ctrl |= mask << (4 + i * 4);
        any |= mask;
    }
    /* Bit 0 enables steering; bit 1 selects built-in L3/L4 mode. */
    nkl_wr(priv, NICW + NIC_STEER_CTRL, ctrl | (any ? 1 : 0));
}

static int nkl_open(struct net_device *ndev)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    int ret, i, q, irqs = 0, rx_up = 0;

    for (q = 0; q < NKL_NRXQ; q++)
        napi_enable(&priv->rxq[q].napi);
    for (q = 0; q < NKL_NTXQ; q++)
        napi_enable(&priv->txq[q].napi);

    for (q = 0; q < NKL_NTXQ; q++) {
        char *name = devm_kasprintf(priv->dev, GFP_KERNEL,
                                    "nkl-nic-tx%d", q);

        ret = request_irq(priv->txq[q].irq, nkl_tx_irq, 0,
                          name ?: "nkl-nic-tx", &priv->txq[q]);
        if (ret)
            goto out;
        irqs++;
    }
    for (q = 0; q < NKL_NRXQ; q++) {
        char *name = devm_kasprintf(priv->dev, GFP_KERNEL,
                                    "nkl-nic-rx%d", q);

        ret = request_irq(priv->rxq[q].irq, nkl_rx_irq, 0,
                          name ?: "nkl-nic-rx", &priv->rxq[q]);
        if (ret)
            goto out;
        rx_up++;
    }

    /* Pin queue q's completion interrupt to CPU q. The PL raises one line
     * per queue pair direction, and the kernel otherwise delivers all of
     * them to CPU0: measured with -P4, TX completions alone kept one A53
     * in softirq at ~79% while the other three idled. Affinity does not
     * survive a module reload (new IRQ numbers), so it belongs here and
     * not in a per-test script. */
    /* XPS gives each TX queue exactly one producer CPU (measured -P4 at
     * MTU 1500: 5.46 Gbps vs 3.5 when flows hash onto queues), but the
     * producer is staggered one core away from the queue's completion IRQ:
     * a 1:1 map puts a single stream's sender and its TX completion on the
     * same A53, which saturates it (measured -P1: 2.13 Gbps at MTU 1500 and
     * 4.77 at 8972 with 1:1, vs 3.16 and 6.44 staggered). */
    for (q = 0; q < NKL_NTXQ; q++) {
        irq_set_affinity_hint(priv->txq[q].irq,
                              cpumask_of(q % num_online_cpus()));
        if (tx_xps)
            netif_set_xps_queue(ndev,
                                cpumask_of((q + 1) % num_online_cpus()), q);
    }
    for (q = 0; q < NKL_NRXQ; q++)
        irq_set_affinity_hint(priv->rxq[q].irq,
                              cpumask_of(q % num_online_cpus()));

    /* program all four TX and RX queue windows:
     * SQ fetch ring, CQ completion ring, CQ head-shadow publish addr */
    for (q = 0; q < NKL_NTXQ; q++) {
        struct nkl_txq *txq = &priv->txq[q];
        u32 win = TXW + q * Q_STRIDE;

        nkl_wr(priv, win + Q_SQ_BASE_LO, lower_32_bits(txq->sq_dma));
        nkl_wr(priv, win + Q_SQ_BASE_HI, upper_32_bits(txq->sq_dma));
        nkl_wr(priv, win + Q_SQ_TAIL,   txq->sq_tail);
        txq->sq_tail_hw = txq->sq_tail;
        nkl_wr(priv, win + Q_CQ_BASE_LO, lower_32_bits(txq->cq_dma));
        nkl_wr(priv, win + Q_CQ_BASE_HI, upper_32_bits(txq->cq_dma));
        nkl_wr(priv, win + Q_CQ_HEAD,   txq->cq_head);
        nkl_wr(priv, win + Q_CQ_WB_LO,  lower_32_bits(txq->cq_shadow_dma));
        nkl_wr(priv, win + Q_CQ_WB_HI,  upper_32_bits(txq->cq_shadow_dma));
        /* dql state must match the fresh open, not the previous session */
        txq->ring_stopped = false;
        netdev_tx_reset_queue(netdev_get_tx_queue(ndev, q));
    }
    for (q = 0; q < NKL_NRXQ; q++) {
        struct nkl_rxq *rxq = &priv->rxq[q];
        u32 win = RXW + q * Q_STRIDE;

        nkl_wr(priv, win + Q_SQ_BASE_LO, lower_32_bits(rxq->sq_dma));
        nkl_wr(priv, win + Q_SQ_BASE_HI, upper_32_bits(rxq->sq_dma));
        nkl_wr(priv, win + Q_SQ_TAIL,   rxq->sq_tail);
        nkl_wr(priv, win + Q_CQ_BASE_LO, lower_32_bits(rxq->cq_dma));
        nkl_wr(priv, win + Q_CQ_BASE_HI, upper_32_bits(rxq->cq_dma));
        nkl_wr(priv, win + Q_CQ_HEAD,   rxq->cq_head);
        nkl_wr(priv, win + Q_CQ_WB_LO,  lower_32_bits(rxq->cq_shadow_dma));
        nkl_wr(priv, win + Q_CQ_WB_HI,  upper_32_bits(rxq->cq_shadow_dma));
    }

    nkl_rss_apply(priv);

    /* GT defaults + MAC on, then wait for the PCS to lock */
    nkl_macphy_init(priv);
    ret = nkl_wait_link(priv);
    if (ret) {
        dev_warn(priv->dev, "link never came up\n");
        goto out;
    }

    /* Post a full set of free buffers on EVERY RX queue. With steering
     * off the PL completes on the buffer's own queue, so this is what
     * spreads the traffic over the four NAPIs without any page ever
     * changing queue. Each queue's ring holds NKL_RX_RING records, so
     * the total is NKL_NRXQ * NKL_RX_RING buffers. */
    /* Post a full set of free buffers on EVERY RX queue. With steering
     * off the PL completes on the buffer's own queue, so this is what
     * spreads the traffic over the four NAPIs, and the per-queue page
     * table above keeps every page on the core that allocated it.
     * (Posting on all four was unusable until the pcie-sq-engine
     * fetch-ownership fix: a descriptor built while a previous one waited
     * for bd_go paired a new operand with the previous room, so two of
     * the four queues stalled after ~12 records.) */
    for (q = 0; q < NKL_NRXQ; q++) {
        struct nkl_rxq *rxq = &priv->rxq[q];

        /* top up only what the ring can still take: after a pause the
         * driver's outstanding count over-states the ring (the sink ate
         * records whose completions never came) */
        for (i = 0; i < NKL_RX_RING; i++)
            if (!rxq->pages[i] &&
                rxq->sq_tail - rxq->cq_head < NKL_RX_RING)
                nkl_rx_post(rxq, i);
        wmb();
        nkl_wr(priv, RXW + q * Q_STRIDE + Q_SQ_TAIL, rxq->sq_tail);
    }

    /* Enable all queues last (QCTL ENABLE); bases are programmed above */
    for (q = 0; q < NKL_NRXQ; q++)
        nkl_wr(priv, RXW + q * Q_STRIDE + Q_CTL, NKL_QCTL_ENABLE);
    for (q = 0; q < NKL_NTXQ; q++)
        nkl_wr(priv, TXW + q * Q_STRIDE + Q_CTL, NKL_QCTL_ENABLE);


    if (nkl_rd(priv, NICW + NIC_STATUS) & (1 << 5))
        netif_carrier_on(ndev);
    else
        netif_carrier_off(ndev);
    netif_tx_start_all_queues(ndev);
    schedule_delayed_work(&priv->link_work,
                          msecs_to_jiffies(NKL_LINK_POLL_MS));
    return 0;

out:
    nkl_wr(priv, MACPHY + MAC_CTRL, 0x0);
    while (rx_up--)
        free_irq(priv->rxq[rx_up].irq, &priv->rxq[rx_up]);
    while (irqs--)
        free_irq(priv->txq[irqs].irq, &priv->txq[irqs]);
    for (q = 0; q < NKL_NTXQ; q++)
        napi_disable(&priv->txq[q].napi);
    for (q = 0; q < NKL_NRXQ; q++)
        napi_disable(&priv->rxq[q].napi);
    return ret;
}

static int nkl_stop(struct net_device *ndev)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    int i, q;

    netif_tx_stop_all_queues(ndev);
    netif_carrier_off(ndev);
    cancel_delayed_work_sync(&priv->link_work);

    /* stop new traffic + drain; do NOT issue QCTL RESET here (that would
     * clear engine cursors the driver keeps across open/stop) */
    nkl_wr(priv, MACPHY + MAC_CTRL, 0x0);

    for (q = 0; q < NKL_NRXQ; q++)
        disable_irq(priv->rxq[q].irq);
    for (q = 0; q < NKL_NTXQ; q++)
        disable_irq(priv->txq[q].irq);
    for (q = 0; q < NKL_NRXQ; q++)
        napi_disable(&priv->rxq[q].napi);
    for (q = 0; q < NKL_NTXQ; q++)
        napi_disable(&priv->txq[q].napi);

    for (q = 0; q < NKL_NTXQ; q++) {
        struct nkl_txq *txq = &priv->txq[q];

        nkl_tx_flush_db(priv, txq, TXW + q * Q_STRIDE);
        for (i = 0; i < 10000 && txq->cq_head != txq->sq_tail; i++) {
            nkl_tx_complete(txq, 0);
            udelay(10);
        }
        if (txq->cq_head != txq->sq_tail)
            dev_warn(priv->dev,
                     "stop: txq%d %u TX descriptors never completed\n",
                     q, txq->sq_tail - txq->cq_head);
    }
    for (q = 0; q < NKL_NRXQ; q++)
        while (nkl_rx_poll(&priv->rxq[q], NKL_RX_RING))
            ;

    for (q = 0; q < NKL_NRXQ; q++) {
        irq_set_affinity_hint(priv->rxq[q].irq, NULL);
        free_irq(priv->rxq[q].irq, &priv->rxq[q]);
    }
    for (q = 0; q < NKL_NTXQ; q++) {
        irq_set_affinity_hint(priv->txq[q].irq, NULL);
        free_irq(priv->txq[q].irq, &priv->txq[q]);
    }

    for (q = 0; q < NKL_NTXQ; q++) {
        struct nkl_txq *txq = &priv->txq[q];

        for (i = 0; i < NKL_RING; i++) {
            nkl_tx_unmap_slot(priv, txq, i);
            txq->seg_len[i] = 0;
            txq->seg_last[i] = false;
            if (txq->skb[i]) {
                dev_kfree_skb_any(txq->skb[i]);
                txq->skb[i] = NULL;
            }
        }
    }
    return 0;
}

static void nkl_get_stats64(struct net_device *ndev,
                            struct rtnl_link_stats64 *st)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    int q;

    for (q = 0; q < NKL_NTXQ; q++) {
        st->tx_packets += priv->txq[q].packets;
        st->tx_bytes += priv->txq[q].bytes;
        st->tx_dropped += priv->txq[q].dropped;
        st->tx_errors += priv->txq[q].errs;
    }
    for (q = 0; q < NKL_NRXQ; q++) {
        st->rx_packets += priv->rxq[q].packets;
        st->rx_bytes += priv->rxq[q].bytes;
        st->rx_dropped += priv->rxq[q].dropped;
        st->rx_errors += priv->rxq[q].errs;
    }
}

static const struct net_device_ops nkl_netdev_ops = {
    .ndo_open             = nkl_open,
    .ndo_stop             = nkl_stop,
    .ndo_start_xmit       = nkl_start_xmit,
    .ndo_get_stats64      = nkl_get_stats64,
    .ndo_set_mac_address  = eth_mac_addr,
    .ndo_tx_timeout       = nkl_tx_timeout,
    .ndo_poll_controller  = nkl_poll_controller,
};

/* ---- SFP EEPROM over the PL i2c-host ---- */

/* Enable discipline is load-bearing: pushing the TX FIFO while
 * ENABLE=0 wedges the engine (observed on this block). CTRL=0 reset,
 * config, then CTRL=1 as its own write, then never disable. */
static int nkl_sfp_init(struct nkl_nic *priv)
{
    int i;

    if (priv->sfp_ready)
        return 0;

    nkl_wr(priv, I2C_CTRL, 0x0);
    nkl_wr(priv, I2C_DIV, 500 | (500 << 16));       /* 100 kHz @ 100 MHz */
    nkl_wr(priv, I2C_TIMEOUT, 100000);              /* 1 ms stretch */
    nkl_wr(priv, I2C_IRQ_ST, 0x3f);
    nkl_wr(priv, I2C_CTRL, 0x1);

    /* bus recovery: an aborted transaction can leave the module
     * holding SDA — clock it out */
    if ((nkl_rd(priv, I2C_STATUS) & 0xc0) != 0xc0) {
        nkl_wr(priv, I2C_CTRL, 0x1 | 0x8);
        for (i = 0; i < 10000; i++) {
            if ((nkl_rd(priv, I2C_STATUS) & 0xc0) == 0xc0)
                break;
            udelay(1);
        }
        nkl_wr(priv, I2C_IRQ_ST, 0x3f);
    }
    priv->sfp_ready = true;
    return 0;
}

/* Read len bytes at byte offset off from the device at addr (0x50=A0h
 * base page, 0x51=A2h DOM). Process context; caller holds sfp_lock. */
static int nkl_sfp_read(struct nkl_nic *priv, u8 addr, u8 off,
                        u8 *buf, u32 len)
{
    unsigned long deadline = jiffies + HZ;
    u32 total = len + 3;    /* addr-w + offset + restart-addr-r + reads */
    u32 ei = 0, got = 0;
    u8 done0;

    nkl_sfp_init(priv);

    done0 = (nkl_rd(priv, I2C_STATUS) >> 24) & 0xff;
    nkl_wr(priv, I2C_IRQ_ST, 0x3f);

    for (;;) {
        u32 st = nkl_rd(priv, I2C_STATUS);

        /* the engine stalls SCL when the RX FIFO fills: drain as we go */
        while (got < len) {
            u32 v = nkl_rd(priv, I2C_RX_FIFO);

            if (!(v & (1 << 8)))
                break;
            buf[got++] = v & 0xff;
        }
        while (ei < total && ((st >> 8) & 0xff) < 16) {
            u32 ent;

            if (ei == 0)
                ent = addr << 1;
            else if (ei == 1)
                ent = off;
            else if (ei == 2)
                ent = (addr << 1 | 1) | I2C_ENT_RESTART;
            else
                ent = I2C_ENT_READ |
                      (ei == total - 1 ? I2C_ENT_STOP : 0);
            nkl_wr(priv, I2C_TX_FIFO, ent);
            ei++;
            st = nkl_rd(priv, I2C_STATUS);
        }
        if (ei == total && (((st >> 24) & 0xff) != done0))
            break;
        if (time_after(jiffies, deadline))
            return -ETIMEDOUT;
        usleep_range(100, 200);
    }

    while (got < len) {
        u32 v = nkl_rd(priv, I2C_RX_FIFO);

        if (!(v & (1 << 8)))
            break;
        buf[got++] = v & 0xff;
    }
    if (nkl_rd(priv, I2C_IRQ_ST) & 0x2)
        return -ENODEV;     /* module NACKed */
    return got == len ? 0 : -EIO;
}

static int nkl_get_module_info(struct net_device *ndev,
                               struct ethtool_modinfo *mi)
{
    mi->type = ETH_MODULE_SFF_8472;
    mi->eeprom_len = ETH_MODULE_SFF_8472_LEN;   /* 512: A0h + A2h DOM */
    return 0;
}

static int nkl_get_module_eeprom(struct net_device *ndev,
                                 struct ethtool_eeprom *ee, u8 *data)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    u32 done = 0;
    int ret = 0;

    mutex_lock(&priv->sfp_lock);
    while (done < ee->len) {
        u32 pos = ee->offset + done;
        u32 chunk = min_t(u32, ee->len - done, 256 - (pos & 0xff));

        ret = nkl_sfp_read(priv, 0x50 + (pos >> 8), pos & 0xff,
                           data + done, chunk);
        if (ret) {
            /* partial dump (e.g. no A2h DOM page): return what we got */
            ee->len = done;
            ret = done ? 0 : ret;
            break;
        }
        done += chunk;
    }
    mutex_unlock(&priv->sfp_lock);
    return ret;
}

static void nkl_get_drvinfo(struct net_device *ndev,
                            struct ethtool_drvinfo *info)
{
    struct nkl_nic *priv = netdev_priv(ndev);

    strscpy(info->driver, "nkl-nic", sizeof(info->driver));
    strscpy(info->bus_info, dev_name(priv->dev), sizeof(info->bus_info));
}

static int nkl_get_link_ksettings(struct net_device *ndev,
                                  struct ethtool_link_ksettings *cmd)
{
    /* fixed 10GBASE-R link, no autoneg */
    ethtool_link_ksettings_add_link_mode(cmd, supported, 10000baseSR_Full);
    ethtool_link_ksettings_add_link_mode(cmd, advertising, 10000baseSR_Full);
    cmd->base.speed = SPEED_10000;
    cmd->base.duplex = DUPLEX_FULL;
    cmd->base.port = PORT_FIBRE;
    cmd->base.autoneg = AUTONEG_DISABLE;
    return 0;
}

static void nkl_get_ringparam(struct net_device *ndev,
                              struct ethtool_ringparam *ring,
                              struct kernel_ethtool_ringparam *kring,
                              struct netlink_ext_ack *extack)
{
    ring->rx_max_pending = NKL_RX_RING;
    ring->tx_max_pending = NKL_RING;
    ring->rx_pending = NKL_RX_RING;
    ring->tx_pending = NKL_RING;
}

/* ---- ethtool stats: PL-side drop/overflow visibility ---- */

static const char nkl_test_names[][ETH_GSTRING_LEN] = {
    "probe_rd_latency",
    "probe_wr_latency",
    "probe_rd_bw_sweep",
    "probe_wr_bw_sweep",
    "probe_depth_sweep",
    "probe_fixed_addr",
};
#define NKL_NTESTS  ARRAY_SIZE(nkl_test_names)

static const char nkl_stat_names[][ETH_GSTRING_LEN] = {
    "rx_pl_ibuf_low_water", /* NIC_STATUS[6]: sticky free_count < 71.
                              * Top-level occupancy watermark, not an
                              * admission event or drop count. */
    "rx_pl_ibuf_free",      /* instantaneous, not a counter */
    "rx_pl_tx_busy",
    "rx_pl_rx_busy",
    "rxq0_packets", "rxq1_packets", "rxq2_packets", "rxq3_packets",
    "rxq0_dropped", "rxq1_dropped", "rxq2_dropped", "rxq3_dropped",
    /* recovery */
    "recover_count", "recover_reason", "recover_dirty", "tx_degraded",
    "needs_reload", "sq_err_rx", "sq_err_tx", "dma_err", "ibuf_free_min",
    "rxq0_stale", "rxq1_stale", "rxq2_stale", "rxq3_stale",
    "tx_frames", "tx_linear", "tx_aligned",
    "tx_segs", "rx_segs",
    /* 32-bit PL MAC frame counters (macphy10_top 0xE048/0xE04C/0xE050) */
    "mac_rx_frames", "mac_tx_frames", "mac_rx_err_frames",
    "rx_pl_rss_fallback",
};

static void nkl_get_strings(struct net_device *ndev, u32 stringset,
                            u8 *data)
{
    if (stringset == ETH_SS_STATS)
        memcpy(data, nkl_stat_names, sizeof(nkl_stat_names));
    else if (stringset == ETH_SS_TEST)
        memcpy(data, nkl_test_names, sizeof(nkl_test_names));
}

static int nkl_get_sset_count(struct net_device *ndev, int sset)
{
    if (sset == ETH_SS_STATS)
        return ARRAY_SIZE(nkl_stat_names);
    if (sset == ETH_SS_TEST)
        return NKL_NTESTS;
    return -EOPNOTSUPP;
}

static void nkl_get_ethtool_stats(struct net_device *ndev,
                                  struct ethtool_stats *stats, u64 *data)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    u32 st = nkl_rd(priv, NICW + NIC_STATUS);
    u32 mst = nkl_rd(priv, MACPHY + MAC_STATUS);

    int q;

    data[0] = (st >> 6) & 1;
    data[1] = nkl_rd(priv, NICW + NIC_IBUF_FREE); /* ibuf free count */
    data[2] = mst & 1;                      /* MAC_STATUS[0] = tx_busy */
    data[3] = (mst >> 1) & 1;               /* MAC_STATUS[1] = rx_busy */
    for (q = 0; q < NKL_NRXQ; q++) {
        data[4 + q] = priv->rxq[q].packets;
        data[8 + q] = priv->rxq[q].dropped;
    }
    data[12] = priv->recover_count;
    data[13] = priv->recover_reason;
    data[14] = priv->recover_dirty;
    data[15] = priv->tx_degraded;
    data[16] = priv->needs_reload;
    data[17] = priv->sq_err_rx;
    data[18] = priv->sq_err_tx;
    data[19] = priv->dma_err;
    data[20] = priv->ibuf_free_min;
    for (q = 0; q < NKL_NRXQ; q++)
        data[21 + q] = priv->rxq[q].stale;
    data[25] = 0;
    data[26] = 0;
    data[27] = 0;
    data[28] = 0;
    for (q = 0; q < NKL_NTXQ; q++) {
        data[25] += priv->txq[q].tx_frames;
        data[26] += priv->txq[q].tx_linear;
        data[27] += priv->txq[q].tx_aligned;
        data[28] += priv->txq[q].tx_segs;
    }
    data[29] = 0;
    for (q = 0; q < NKL_NRXQ; q++)
        data[29] += priv->rxq[q].rx_segs;
    /* 32-bit PL MAC frame counters from macphy10_top's vendor page. */
    data[30] = nkl_rd(priv, MACPHY + MAC_RX_FRAMES);
    data[31] = nkl_rd(priv, MACPHY + MAC_TX_FRAMES);
    data[32] = nkl_rd(priv, MACPHY + MAC_RX_ERR_F);
    data[33] = nkl_rd(priv, NICW + NIC_RSS_FALLBACK);
}

/* ---- PHV-time L3/L4 receive flow hashing ---- */
static int nkl_rss_flow_type(u32 flow)
{
    switch (flow) {
    case TCP_V4_FLOW: return NKL_RSS_TCP4;
    case UDP_V4_FLOW: return NKL_RSS_UDP4;
    case TCP_V6_FLOW: return NKL_RSS_TCP6;
    case UDP_V6_FLOW: return NKL_RSS_UDP6;
    case IPV4_FLOW:   return NKL_RSS_IP4;
    case IPV6_FLOW:   return NKL_RSS_IP6;
    default:          return -EOPNOTSUPP;
    }
}

static int nkl_get_rxnfc(struct net_device *ndev,
                         struct ethtool_rxnfc *cmd,
                         u32 *rule_locs)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    int type;

    if (cmd->cmd == ETHTOOL_GRXRINGS) {
        cmd->data = NKL_NRXQ;
        return 0;
    }
    if (cmd->cmd != ETHTOOL_GRXFH)
        return -EOPNOTSUPP;
    type = nkl_rss_flow_type(cmd->flow_type);
    if (type < 0)
        return type;
    cmd->data = priv->rss_mask[type];
    return 0;
}

static int nkl_set_rxnfc(struct net_device *ndev,
                         struct ethtool_rxnfc *cmd)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    u32 allowed = RXH_IP_SRC | RXH_IP_DST |
                  RXH_L4_B_0_1 | RXH_L4_B_2_3;
    int type;

    if (cmd->cmd != ETHTOOL_SRXFH)
        return -EOPNOTSUPP;
    type = nkl_rss_flow_type(cmd->flow_type);
    if (type < 0)
        return type;
    if (type == NKL_RSS_IP4 || type == NKL_RSS_IP6)
        allowed &= ~(RXH_L4_B_0_1 | RXH_L4_B_2_3);
    if (cmd->data & ~allowed)
        return -EINVAL;
    priv->rss_mask[type] = cmd->data;
    nkl_rss_apply(priv);
    return 0;
}
static void nkl_get_channels(struct net_device *ndev,
                             struct ethtool_channels *ch)
{
    ch->max_tx = NKL_NTXQ;
    ch->max_rx = NKL_NRXQ;
    ch->tx_count = NKL_NTXQ;
    ch->rx_count = NKL_NRXQ;
}

static int nkl_get_ts_info(struct net_device *ndev,
                           struct ethtool_ts_info *info)
{
    /* no PHC in the PL; software timestamps only */
    info->so_timestamping = SOF_TIMESTAMPING_TX_SOFTWARE |
                            SOF_TIMESTAMPING_RX_SOFTWARE |
                            SOF_TIMESTAMPING_SOFTWARE;
    info->phc_index = -1;
    info->tx_types = (1 << HWTSTAMP_TX_OFF);
    info->rx_filters = (1 << HWTSTAMP_FILTER_NONE);
    return 0;
}

static void nkl_get_wol(struct net_device *ndev, struct ethtool_wolinfo *wol)
{
    wol->supported = 0;
    wol->wolopts = 0;
}

static void nkl_get_pauseparam(struct net_device *ndev,
                               struct ethtool_pauseparam *pause)
{
    /* no 802.3x flow control in mac10 */
    pause->autoneg = AUTONEG_DISABLE;
    pause->rx_pause = 0;
    pause->tx_pause = 0;
}

/* register dump for ethtool -d: NIC window, the four TX queue windows
 * and the four RX queue windows. Every window uses plain 4-byte register
 * stride (the PS GP0 port is 128-bit and handles unaligned lanes). */
#define NKL_REGS_VER    4
/* NIC page (21 rows) + 4 TX + 4 RX queue windows (16 rows each) + 3 MAC
 * frame-count rows from macphy10_top (0xE048/0xE04C/0xE050). */
#define NKL_NIC_REGS    21
#define NKL_Q_REGS      16
#define NKL_REGS_SLOTS  (NKL_NIC_REGS + NKL_NTXQ * NKL_Q_REGS + \
                          NKL_NRXQ * NKL_Q_REGS + 3)
#define NKL_REGS_LEN    (NKL_REGS_SLOTS * 4)

static int nkl_get_regs_len(struct net_device *ndev)
{
    return NKL_REGS_LEN;
}

static void nkl_get_regs(struct net_device *ndev,
                         struct ethtool_regs *regs, void *p)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    u32 *buf = p;
    int i, q, n = 0;

    regs->version = NKL_REGS_VER;
    for (i = 0; i < NKL_NIC_REGS; i++)
        buf[n++] = nkl_rd(priv, NICW + i * 4);
    for (q = 0; q < NKL_NTXQ; q++)
        for (i = 0; i < NKL_Q_REGS; i++)
            buf[n++] = nkl_rd(priv, TXW + q * Q_STRIDE + i * 4);
    for (q = 0; q < NKL_NRXQ; q++)
        for (i = 0; i < NKL_Q_REGS; i++)
            buf[n++] = nkl_rd(priv, RXW + q * Q_STRIDE + i * 4);
    buf[n++] = nkl_rd(priv, MACPHY + MAC_TX_FRAMES);
    buf[n++] = nkl_rd(priv, MACPHY + MAC_RX_FRAMES);
    buf[n++] = nkl_rd(priv, MACPHY + MAC_RX_ERR_F);
}

/* ---- AXI probe + ethtool self-test (pcie-bench style) ----
 * A probe is a cookie[31]=1 TXQ0 descriptor using the unified RD/WR ABI:
 *   cookie[26]    is_write (0 = TX read port, 1 = forwarded to RX write port)
 *   cookie[25]    relax    (AXI DMA ordering hint)
 *   cookie[24]    fixed    (1 = hold address fixed, 0 = stride by size)
 *   cookie[23:16] depth    (1..32 outstanding ops)
 *   cookie[15:8]  lg2      (count = 1 << min(lg2, 14))
 *   len[13:0]     size     (clamped to 16..1024 B)
 * Completion returns {bytes[63:32], cycles[31:0]} (100 MHz, 10 ns/cyc).
 * Queue 0 is quiesced (subqueue stopped, IRQ+NAPI disabled) so the
 * test exclusively consumes its completions; RX rings stay untouched. */
#define NKL_PROBE_ORDER 8                   /* 1 MiB scratch buffer */
#define NKL_PROBE_SZ    (PAGE_SIZE << NKL_PROBE_ORDER)
#define NKL_PROBE_FIXED BIT(24)
#define NKL_PROBE_RELAX BIT(25)
#define NKL_PROBE_WRITE BIT(26)

static int nkl_probe_once(struct nkl_nic *priv, dma_addr_t buf_dma,
                          u32 size, u32 lg2, u32 depth, u32 flags,
                          u32 *cycles, u32 *bytes)
{
    struct nkl_txq *txq = &priv->txq[0];
    u32 cookie = BIT(31) | flags | ((depth & 0xff) << 16) |
                 ((lg2 & 0xff) << 8) | 0xA5;
    int i;

    priv->probe_done = false;
    nkl_tx_desc(txq, txq->sq_tail, buf_dma, size, cookie,
                false, NULL, false);
    txq->sq_tail++;
    wmb();
    nkl_wr(priv, TXW + Q_SQ_TAIL, txq->sq_tail);
    txq->sq_tail_hw = txq->sq_tail;

    for (i = 0; i < 500000; i++) {
        if (READ_ONCE(priv->probe_done))
            break;
        nkl_tx_complete(txq, 0);   /* NAPI is disabled: we own the CQ */
        udelay(1);
    }
    if (!priv->probe_done)
        return -ETIMEDOUT;
    if (priv->probe_err)
        return -EIO;
    *cycles = priv->probe_cycles;
    *bytes = priv->probe_bytes;
    return 0;
}

static void nkl_probe_sort_u32(u32 *arr, int n)
{
    int i, j;

    for (i = 1; i < n; i++) {
        u32 key = arr[i];

        for (j = i - 1; j >= 0 && arr[j] > key; j--)
            arr[j + 1] = arr[j];
        arr[j + 1] = key;
    }
}

static int nkl_probe_lat_dir(struct nkl_nic *priv, dma_addr_t buf_dma,
                             bool is_write, u32 size, int n)
{
    struct net_device *ndev = priv->ndev;
    u32 samples[64];
    u32 hist[32];
    u32 flags = is_write ? (NKL_PROBE_WRITE | NKL_PROBE_RELAX) : 0;
    const char *dir = is_write ? "wr" : "rd";
    u64 sum = 0;
    u32 cyc, byt;
    char hbuf[192];
    int i, pos = 0, ret;

    if (n > ARRAY_SIZE(samples))
        n = ARRAY_SIZE(samples);
    memset(hist, 0, sizeof(hist));
    for (i = 0; i < n; i++) {
        ret = nkl_probe_once(priv, buf_dma, size, 0, 1, flags, &cyc, &byt);
        if (ret) {
            netdev_info(ndev, "probe %s lat %uB: FAILED (%d)\n",
                        dir, size, ret);
            return ret;
        }
        samples[i] = cyc;
        sum += cyc;
        hist[min_t(int, fls(cyc), 31)]++;
    }
    nkl_probe_sort_u32(samples, n);
    hbuf[0] = '\0';
    for (i = 0; i < 32 && pos < (int)sizeof(hbuf) - 16; i++) {
        if (hist[i])
            pos += scnprintf(hbuf + pos, sizeof(hbuf) - pos,
                             " [%u..%u]=%u",
                             i ? (1U << (i - 1)) * 10 : 0,
                             ((1U << i) - 1) * 10, hist[i]);
    }
    netdev_info(ndev,
                "probe %s lat %uB n=%d: min=%u p50=%u p99=%u max=%u avg=%u ns | hist(ns):%s\n",
                dir, size, n,
                samples[0] * 10,
                samples[n / 2] * 10,
                samples[(n * 99) / 100] * 10,
                samples[n - 1] * 10,
                (u32)div64_u64(sum * 10, n),
                hbuf);
    return 0;
}

static void nkl_self_test(struct net_device *ndev,
                          struct ethtool_test *etest, u64 *data)
{
    struct nkl_nic *priv = netdev_priv(ndev);
    struct nkl_txq *txq = &priv->txq[0];
    struct page *pg;
    dma_addr_t buf_dma;
    bool owned_buf = false;
    u32 cyc, byt;
    int i, ret;

    static const u32 lat_sizes[] = { 16, 64, 128, 256, 512, 1024 };
    static const struct { u32 size, lg2; } bw_sizes[] = {
        {   16, 10 }, {   64, 10 }, {   65, 10 },
        {  128, 10 }, {  129, 10 }, {  255, 10 },
        {  256, 10 }, {  512,  9 }, { 1024,  8 },
    };
    static const u32 depths[] = { 1, 2, 4, 8, 16, 32 };

    if (!netif_running(ndev)) {
        netdev_info(ndev, "self-test: interface must be up\n");
        etest->flags |= ETH_TEST_FL_FAILED;
        for (i = 0; i < NKL_NTESTS; i++)
            data[i] = 1;
        return;
    }

    /* Allocate a 1 MiB cacheable scratch buffer so 1024 x 1024B /
     * 256 x 1024B sweeps stay strictly within one contiguous mapping. */
    pg = alloc_pages(GFP_KERNEL | __GFP_COMP, NKL_PROBE_ORDER);
    if (pg) {
        buf_dma = dma_map_single(priv->dev, page_address(pg),
                                 NKL_PROBE_SZ, DMA_BIDIRECTIONAL);
        if (dma_mapping_error(priv->dev, buf_dma)) {
            __free_pages(pg, NKL_PROBE_ORDER);
            pg = NULL;
        } else {
            dma_sync_single_for_device(priv->dev, buf_dma,
                                       NKL_PROBE_SZ, DMA_BIDIRECTIONAL);
            owned_buf = true;
        }
    }
    if (!owned_buf) {
        buf_dma = txq->bufs[0].dma;
        netdev_warn(ndev, "self-test: 1 MiB alloc failed, falling back to 16 KiB slot\n");
    }

    for (i = 0; i < NKL_NTESTS; i++)
        data[i] = 0;

    netif_stop_subqueue(ndev, 0);
    disable_irq(txq->irq);
    napi_disable(&txq->napi);

    /* [0] Read latency histogram + size sweep */
    ret = nkl_probe_lat_dir(priv, buf_dma, false, 128, 64);
    for (i = 0; !ret && i < ARRAY_SIZE(lat_sizes); i++) {
        if (!owned_buf && lat_sizes[i] > 128)
            break;
        ret = nkl_probe_lat_dir(priv, buf_dma, false, lat_sizes[i], 32);
    }
    if (ret) {
        data[0] = 1;
        etest->flags |= ETH_TEST_FL_FAILED;
    }

    /* [1] Write latency histogram + size sweep */
    ret = nkl_probe_lat_dir(priv, buf_dma, true, 128, 64);
    for (i = 0; !ret && i < ARRAY_SIZE(lat_sizes); i++) {
        if (!owned_buf && lat_sizes[i] > 128)
            break;
        ret = nkl_probe_lat_dir(priv, buf_dma, true, lat_sizes[i], 32);
    }
    if (ret) {
        data[1] = 1;
        etest->flags |= ETH_TEST_FL_FAILED;
    }

    /* [2] Read bandwidth saw-tooth sweep (depth=16) */
    for (i = 0; i < ARRAY_SIZE(bw_sizes); i++) {
        u32 lg2 = owned_buf ? bw_sizes[i].lg2 : min_t(u32, bw_sizes[i].lg2, 6);

        if (!owned_buf && (bw_sizes[i].size << lg2) > NKL_BUF_SZ)
            continue;
        ret = nkl_probe_once(priv, buf_dma, bw_sizes[i].size, lg2, 16, 0,
                             &cyc, &byt);
        if (ret || !cyc) {
            data[2] = 1;
            etest->flags |= ETH_TEST_FL_FAILED;
            netdev_info(ndev, "probe rd bw %uB: FAILED (%d)\n",
                        bw_sizes[i].size, ret);
            break;
        }
        netdev_info(ndev,
                    "probe rd bw size=%4uB cnt=%4u dep=16: %6u cyc = %4u MB/s\n",
                    bw_sizes[i].size, 1U << lg2, cyc,
                    (u32)div64_u64((u64)byt * 100, cyc));
    }

    /* [3] Write bandwidth saw-tooth sweep (depth=16, relax=1) */
    for (i = 0; i < ARRAY_SIZE(bw_sizes); i++) {
        u32 lg2 = owned_buf ? bw_sizes[i].lg2 : min_t(u32, bw_sizes[i].lg2, 6);

        if (!owned_buf && (bw_sizes[i].size << lg2) > NKL_BUF_SZ)
            continue;
        ret = nkl_probe_once(priv, buf_dma, bw_sizes[i].size, lg2, 16,
                             NKL_PROBE_WRITE | NKL_PROBE_RELAX, &cyc, &byt);
        if (ret || !cyc) {
            data[3] = 1;
            etest->flags |= ETH_TEST_FL_FAILED;
            netdev_info(ndev, "probe wr bw %uB: FAILED (%d)\n",
                        bw_sizes[i].size, ret);
            break;
        }
        netdev_info(ndev,
                    "probe wr bw size=%4uB cnt=%4u dep=16: %6u cyc = %4u MB/s\n",
                    bw_sizes[i].size, 1U << lg2, cyc,
                    (u32)div64_u64((u64)byt * 100, cyc));
    }

    /* [4] Concurrency depth sweep (128B, Little's Law, RD + WR) */
    for (i = 0; i < ARRAY_SIZE(depths); i++) {
        u32 lg2 = owned_buf ? 10 : 6;
        u32 r_cyc, r_byt, w_cyc, w_byt;

        ret = nkl_probe_once(priv, buf_dma, 128, lg2, depths[i], 0,
                             &r_cyc, &r_byt);
        if (!ret && r_cyc)
            ret = nkl_probe_once(priv, buf_dma, 128, lg2, depths[i],
                                 NKL_PROBE_WRITE | NKL_PROBE_RELAX,
                                 &w_cyc, &w_byt);
        if (ret || !r_cyc || !w_cyc) {
            data[4] = 1;
            etest->flags |= ETH_TEST_FL_FAILED;
            netdev_info(ndev, "probe depth=%u: FAILED (%d)\n", depths[i], ret);
            break;
        }
        netdev_info(ndev,
                    "probe dep=%2u 128B x%u: rd=%4u MB/s (%u cyc) wr=%4u MB/s (%u cyc)\n",
                    depths[i], 1U << lg2,
                    (u32)div64_u64((u64)r_byt * 100, r_cyc), r_cyc,
                    (u32)div64_u64((u64)w_byt * 100, w_cyc), w_cyc);
    }

    /* [5] Fixed-address vs sequential streaming (128B, depth=16) */
    {
        u32 lg2 = owned_buf ? 10 : 6;
        u32 rf_cyc, rf_byt, wf_cyc, wf_byt;

        ret = nkl_probe_once(priv, buf_dma, 128, lg2, 16, NKL_PROBE_FIXED,
                             &rf_cyc, &rf_byt);
        if (!ret && rf_cyc)
            ret = nkl_probe_once(priv, buf_dma, 128, lg2, 16,
                                 NKL_PROBE_WRITE | NKL_PROBE_RELAX |
                                 NKL_PROBE_FIXED, &wf_cyc, &wf_byt);
        if (ret || !rf_cyc || !wf_cyc) {
            data[5] = 1;
            etest->flags |= ETH_TEST_FL_FAILED;
            netdev_info(ndev, "probe fixed-addr: FAILED (%d)\n", ret);
        } else {
            netdev_info(ndev,
                        "probe fixed 128B x%u dep=16: rd=%4u MB/s (%u cyc) wr=%4u MB/s (%u cyc)\n",
                        1U << lg2,
                        (u32)div64_u64((u64)rf_byt * 100, rf_cyc), rf_cyc,
                        (u32)div64_u64((u64)wf_byt * 100, wf_cyc), wf_cyc);
        }
    }

    napi_enable(&txq->napi);
    enable_irq(txq->irq);
    netif_wake_subqueue(ndev, 0);

    if (owned_buf) {
        dma_unmap_single(priv->dev, buf_dma, NKL_PROBE_SZ, DMA_BIDIRECTIONAL);
        __free_pages(pg, NKL_PROBE_ORDER);
    }
}

static const struct ethtool_ops nkl_ethtool_ops = {
    .get_drvinfo        = nkl_get_drvinfo,
    .get_link           = ethtool_op_get_link,
    .get_link_ksettings = nkl_get_link_ksettings,
    .get_ringparam      = nkl_get_ringparam,
    .get_channels       = nkl_get_channels,
    .get_rxnfc          = nkl_get_rxnfc,
    .set_rxnfc          = nkl_set_rxnfc,
    .get_ts_info        = nkl_get_ts_info,
    .get_wol            = nkl_get_wol,
    .get_pauseparam     = nkl_get_pauseparam,
    .get_regs_len       = nkl_get_regs_len,
    .get_regs           = nkl_get_regs,
    .self_test          = nkl_self_test,
    .get_strings        = nkl_get_strings,
    .get_sset_count     = nkl_get_sset_count,
    .get_ethtool_stats  = nkl_get_ethtool_stats,
    .get_module_info    = nkl_get_module_info,
    .get_module_eeprom  = nkl_get_module_eeprom,
};

/* ---- probe / remove ---- */

static int nkl_nic_probe(struct platform_device *pdev)
{
    struct device *dev = &pdev->dev;
    struct net_device *ndev;
    struct nkl_nic *priv;
    int ret, i, q;
    char iname[8];

    ndev = alloc_etherdev_mq(sizeof(*priv), NKL_NTXQ);
    if (!ndev)
        return -ENOMEM;
    priv = netdev_priv(ndev);
    priv->dev = dev;
    priv->ndev = ndev;
    platform_set_drvdata(pdev, priv);
    SET_NETDEV_DEV(ndev, dev);

    if (rss_enable) {
        u32 l34 = RXH_IP_SRC | RXH_IP_DST |
                  RXH_L4_B_0_1 | RXH_L4_B_2_3;
        u32 l3 = RXH_IP_SRC | RXH_IP_DST;

        priv->rss_mask[NKL_RSS_TCP4] = l34;
        priv->rss_mask[NKL_RSS_UDP4] = l34;
        priv->rss_mask[NKL_RSS_TCP6] = l34;
        priv->rss_mask[NKL_RSS_UDP6] = l34;
        priv->rss_mask[NKL_RSS_IP4] = l3;
        priv->rss_mask[NKL_RSS_IP6] = l3;
    }

    priv->base = devm_platform_ioremap_resource(pdev, 0);
    if (IS_ERR(priv->base)) {
        ret = PTR_ERR(priv->base);
        goto out_netdev;
    }

    if (nkl_rd(priv, NICW + NIC_MAGIC_OFF) != NIC_MAGIC) {
        dev_err(dev, "NKLN magic missing (bitstream loaded?)\n");
        ret = -ENODEV;
        goto out_netdev;
    }

    ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
    if (ret)
        goto out_netdev;

    for (q = 0; q < NKL_NTXQ; q++) {
        snprintf(iname, sizeof(iname), "tx%d", q);
        priv->txq[q].irq = platform_get_irq_byname(pdev, iname);
        if (priv->txq[q].irq < 0) {
            ret = priv->txq[q].irq;
            goto out_netdev;
        }
        priv->txq[q].priv = priv;
    }
    for (q = 0; q < NKL_NRXQ; q++) {
        snprintf(iname, sizeof(iname), "rx%d", q);
        priv->rxq[q].irq = platform_get_irq_byname(pdev, iname);
        if (priv->rxq[q].irq < 0) {
            ret = priv->rxq[q].irq;
            goto out_netdev;
        }
        priv->rxq[q].priv = priv;
    }

    /* descriptor rings stay coherent (small, word-accessed, and the PL
     * must see writes without CPU-side maintenance); the data pools are
     * cacheable pages instead — see the header comment */
    for (q = 0; q < NKL_NTXQ; q++) {
        struct nkl_txq *txq = &priv->txq[q];

        txq->sq = dma_alloc_coherent(dev, NKL_RING * 16, &txq->sq_dma,
                                     GFP_KERNEL);
        txq->cq = dma_alloc_coherent(dev, NKL_RING * 16, &txq->cq_dma,
                                     GFP_KERNEL);
        txq->bufs = devm_kcalloc(dev, NKL_RING, sizeof(*txq->bufs),
                                 GFP_KERNEL);
        txq->skb = devm_kcalloc(dev, NKL_RING, sizeof(*txq->skb),
                                GFP_KERNEL);
        txq->seg_dma = devm_kcalloc(dev, NKL_RING, sizeof(*txq->seg_dma),
                                    GFP_KERNEL);
        txq->seg_len = devm_kcalloc(dev, NKL_RING, sizeof(*txq->seg_len),
                                    GFP_KERNEL);
        txq->seg_map_type = devm_kcalloc(dev, NKL_RING,
                                         sizeof(*txq->seg_map_type),
                                         GFP_KERNEL);
        txq->seg_last = devm_kcalloc(dev, NKL_RING, sizeof(*txq->seg_last),
                                     GFP_KERNEL);
        if (!txq->sq || !txq->cq || !txq->bufs || !txq->skb ||
            !txq->seg_dma || !txq->seg_len || !txq->seg_map_type ||
            !txq->seg_last) {
            ret = -ENOMEM;
            goto out_free;
        }
        for (i = 0; i < NKL_RING; i++) {
            if (nkl_buf_alloc(dev, &txq->bufs[i])) {
                ret = -ENOMEM;
                goto out_free;
            }
            /* the map hands ownership to the device; TX slots are
             * written by the CPU first, so flip them back once here
             * (steady state re-arms in nkl_tx_complete) */
            nkl_buf_sync_cpu(priv, &txq->bufs[i]);
        }
    }
    for (q = 0; q < NKL_NRXQ; q++) {
        struct nkl_rxq *rxq = &priv->rxq[q];

        rxq->sq = dma_alloc_coherent(dev, NKL_RX_RING * 16, &rxq->sq_dma,
                                     GFP_KERNEL);
        rxq->cq = dma_alloc_coherent(dev, NKL_RX_RING * 16, &rxq->cq_dma,
                                     GFP_KERNEL);
        if (!rxq->sq || !rxq->cq) {
            ret = -ENOMEM;
            goto out_free;
        }
    }

    /* RX page pools: ONE PER QUEUE (the pool alloc side is
     * single-consumer by design; concurrent allocs from 4 NAPI cores
     * corrupt its cache — the multi-core RSS wedge). NO
     * PP_FLAG_DMA_SYNC_DEV: its per-recycle sync covers max_len (9216B
     * = 144 line cleans ≈ 7us/pkt on the A53, measured) and is
     * redundant for this CPU-read-only pattern — the CPU never dirties
     * RX pages, and the completion-side sync_for_cpu invalidates
     * before every CPU read, which is what correctness actually
     * needs. */
    for (q = 0; q < NKL_NRXQ; q++) {
        struct page_pool_params pp = {
            .order    = NKL_RX_PAGE_ORDER,  /* one 16K segment per frame */
            .flags    = PP_FLAG_DMA_MAP,
            .pool_size = NKL_RX_RING + 64,   /* this queue owns a full ring */
            .nid      = NUMA_NO_NODE,
            .dev      = dev,
            .netdev   = ndev,
            .dma_dir  = DMA_FROM_DEVICE,
            .max_len  = NKL_RX_SEG,
            .offset   = 0,
        };

        priv->rxq[q].pool = page_pool_create(&pp);
        if (IS_ERR(priv->rxq[q].pool)) {
            ret = PTR_ERR(priv->rxq[q].pool);
            priv->rxq[q].pool = NULL;
            goto out_free;
        }
    }

    /* The PL queue cursors must be fresh (a fresh ring starts zeroed at
     * cursor 0). Anything else means the PL survived a module reload —
     * refuse explicitly; reload the app (xmutil) first. */
    for (q = 0; q < NKL_NTXQ; q++) {
        if (nkl_rd(priv, TXW + q * Q_STRIDE + Q_SQ_HEAD) ||
            nkl_rd(priv, TXW + q * Q_STRIDE + Q_CQ_TAIL)) {
            dev_err(dev, "PL txq%d cursors not fresh; reload the app "
                         "(xmutil unloadapp/loadapp) before insmod\n", q);
            ret = -EBUSY;
            goto out_free;
        }
    }
    for (q = 0; q < NKL_NRXQ; q++) {
        if (nkl_rd(priv, RXW + q * Q_STRIDE + Q_SQ_HEAD) ||
            nkl_rd(priv, RXW + q * Q_STRIDE + Q_CQ_TAIL)) {
            dev_err(dev, "PL rxq%d cursors not fresh; reload the app "
                         "(xmutil unloadapp/loadapp) before insmod\n", q);
            ret = -EBUSY;
            goto out_free;
        }
    }

    /* one coherent page carries every queue's CQ shadow (4B each):
     * tx q0-3 at +0..+12, rx at +16 */
    priv->shadow_page = dma_alloc_coherent(dev, 64,
                                           &priv->shadow_page_dma,
                                           GFP_KERNEL);
    if (!priv->shadow_page) {
        ret = -ENOMEM;
        goto out_free;
    }
    for (q = 0; q < NKL_NTXQ; q++) {
        priv->txq[q].cq_shadow = priv->shadow_page + q;
        priv->txq[q].cq_shadow_dma = priv->shadow_page_dma + 4 * q;
    }
    for (q = 0; q < NKL_NRXQ; q++) {
        priv->rxq[q].cq_shadow = priv->shadow_page + 4 + q;
        priv->rxq[q].cq_shadow_dma = priv->shadow_page_dma + 16 + 4 * q;
    }
    memset(priv->shadow_page, 0, 64);

    ndev->netdev_ops = &nkl_netdev_ops;
    ndev->ethtool_ops = &nkl_ethtool_ops;
    /* RX carries a folded raw sum over [14, len) plus L2/L3/L4
     * classification. TX checksum metadata travels on the first gather
     * descriptor and ebuf patches the finalized sum on the wire. SG stays:
     * software GSO hard-depends on it and the gather path accepts
     * nonlinear skbs. */
    ndev->hw_features |= NETIF_F_RXCSUM | NETIF_F_HW_CSUM | NETIF_F_SG;
    ndev->features |= NETIF_F_RXCSUM | NETIF_F_HW_CSUM | NETIF_F_SG;
    ndev->min_mtu = 68;
    ndev->max_mtu = 8972;   /* PL max-frame-bytes 9000 covers eth hdr */

    /* two-arg of_get_mac_address (xilinx 6.8 carries the newer API);
     * dev_addr must only be written via eth_hw_addr_set/dev_addr_set
     * (the shadow copy in dev_addr_lists otherwise trips
     * dev_addr_check) */
    {
        u8 mac[ETH_ALEN];

        if (!of_get_mac_address(dev->of_node, mac))
            eth_hw_addr_set(ndev, mac);
        else
            eth_hw_addr_random(ndev);
    }

    for (q = 0; q < NKL_NTXQ; q++)
        netif_napi_add(ndev, &priv->txq[q].napi, nkl_tx_poll);
    for (q = 0; q < NKL_NRXQ; q++)
        netif_napi_add(ndev, &priv->rxq[q].napi, nkl_rx_napi_poll);
    INIT_DELAYED_WORK(&priv->link_work, nkl_link_work);
    INIT_WORK(&priv->reset_work, nkl_reset_work);
    for (q = 0; q < NKL_NTXQ; q++)
        priv->txq[q].stall_jiffies = jiffies;
    for (q = 0; q < NKL_NRXQ; q++) {
        priv->rxq[q].gen = 1;         /* generation 0 is never used */
        priv->rxq[q].stall_jiffies = jiffies;
    }
    ndev->watchdog_timeo = msecs_to_jiffies(1000);
    /* Default NAPI hard-IRQ deferral (20 us flush window, 2 deferred polls);
     * remains runtime-tunable via /sys/class/net/<dev>/{gro_flush_timeout,
     * napi_defer_hard_irqs}. */
    ndev->gro_flush_timeout = 20000;
    ndev->napi_defer_hard_irqs = 2;
    nkl_global = priv;                /* module-param manual trigger */
    mutex_init(&priv->sfp_lock);

    ret = register_netdev(ndev);
    if (ret)
        goto out_napi_del;

    dev_info(dev, "nkl-nic: %s, %d txq + %d rxq\n",
             ndev->name, NKL_NTXQ, NKL_NRXQ);
    return 0;

out_napi_del:
    for (q = 0; q < NKL_NRXQ; q++)
        netif_napi_del(&priv->rxq[q].napi);
    for (q = 0; q < NKL_NTXQ; q++)
        netif_napi_del(&priv->txq[q].napi);
out_free:
    for (q = 0; q < NKL_NTXQ; q++) {
        struct nkl_txq *txq = &priv->txq[q];

        if (txq->sq)
            dma_free_coherent(dev, NKL_RING * 16, txq->sq, txq->sq_dma);
        if (txq->cq)
            dma_free_coherent(dev, NKL_RING * 16, txq->cq, txq->cq_dma);
        if (txq->bufs)
            for (i = 0; i < NKL_RING; i++)
                nkl_buf_free(dev, &txq->bufs[i]);
    }
    /* reclaim still-posted pages to their OWNING pool (pages migrate
     * between queues; page->pp is the allocation pool), then destroy */
    for (q = 0; q < NKL_NRXQ; q++) {
        struct nkl_rxq *rxq = &priv->rxq[q];

        for (i = 0; i < NKL_RX_RING; i++) {
            if (rxq->pages[i]) {
                page_pool_put_full_page(rxq->pages[i]->pp,
                                        rxq->pages[i], false);
                rxq->pages[i] = NULL;
            }
        }
    }
    for (q = 0; q < NKL_NRXQ; q++) {
        if (priv->rxq[q].pool)
            page_pool_destroy(priv->rxq[q].pool);
    }
    for (q = 0; q < NKL_NRXQ; q++) {
        if (priv->rxq[q].sq)
            dma_free_coherent(dev, NKL_RX_RING * 16, priv->rxq[q].sq,
                              priv->rxq[q].sq_dma);
        if (priv->rxq[q].cq)
            dma_free_coherent(dev, NKL_RX_RING * 16, priv->rxq[q].cq,
                              priv->rxq[q].cq_dma);
    }
    if (priv->shadow_page)
        dma_free_coherent(dev, 64, priv->shadow_page,
                          priv->shadow_page_dma);
out_netdev:
    free_netdev(ndev);
    return ret;
}

static int nkl_nic_remove(struct platform_device *pdev)
{
    struct nkl_nic *priv = platform_get_drvdata(pdev);
    struct device *dev = &pdev->dev;
    int i, q;

    nkl_global = NULL;
    unregister_netdev(priv->ndev);
    cancel_delayed_work_sync(&priv->link_work);
    cancel_work_sync(&priv->reset_work);

    /* Quiesce PL DMA before freeing rings/pages so no late fetch or
     * completion hits freed host memory during rmmod or xmutil unloadapp. */
    if (nkl_rd(priv, NICW + NIC_MAGIC_OFF) == NIC_MAGIC) {
        nkl_wr(priv, MACPHY + MAC_CTRL, 0x0);
        nkl_wr(priv, NICW + NIC_PAUSE_CTRL, PAUSE_PHV_RX);
        for (i = 0; i < 5000; i++) {
            if (!(nkl_rd(priv, NICW + NIC_PAUSE_STAT) & PAUSE_RX_BUSY))
                break;
            udelay(10);
        }
        nkl_wr(priv, NICW + NIC_PAUSE_CTRL,
               PAUSE_PHV_RX | PAUSE_SINK_RX | PAUSE_SINK_TX);
        for (i = 0; i < 5000; i++) {
            u32 st = nkl_rd(priv, NICW + NIC_PAUSE_STAT);

            if ((st & (PAUSE_TX_DRAINED | PAUSE_RX_DRAINED)) ==
                (PAUSE_TX_DRAINED | PAUSE_RX_DRAINED))
                break;
            udelay(10);
        }
        for (q = 0; q < NKL_NTXQ; q++)
            nkl_qctl(priv, TXW + q * Q_STRIDE, NKL_QCTL_RESET);
        for (q = 0; q < NKL_NRXQ; q++)
            nkl_qctl(priv, RXW + q * Q_STRIDE, NKL_QCTL_RESET);
        nkl_wr(priv, NICW + NIC_PAUSE_CTRL, 0);
    }

    for (q = 0; q < NKL_NRXQ; q++)
        netif_napi_del(&priv->rxq[q].napi);
    for (q = 0; q < NKL_NTXQ; q++)
        netif_napi_del(&priv->txq[q].napi);
    free_netdev(priv->ndev);
    for (q = 0; q < NKL_NTXQ; q++) {
        struct nkl_txq *txq = &priv->txq[q];

        dma_free_coherent(dev, NKL_RING * 16, txq->sq, txq->sq_dma);
        dma_free_coherent(dev, NKL_RING * 16, txq->cq, txq->cq_dma);
        for (i = 0; i < NKL_RING; i++)
            nkl_buf_free(dev, &txq->bufs[i]);
    }
    for (q = 0; q < NKL_NRXQ; q++) {
        struct nkl_rxq *rxq = &priv->rxq[q];

        for (i = 0; i < NKL_RX_RING; i++) {
            if (rxq->pages[i]) {
                page_pool_put_full_page(rxq->pages[i]->pp,
                                        rxq->pages[i], false);
                rxq->pages[i] = NULL;
            }
            /* a generation the mover may still reference: released only
             * here, at module teardown, never while the rings are live */
            if (rxq->qpages[i]) {
                page_pool_put_full_page(rxq->qpages[i]->pp,
                                        rxq->qpages[i], false);
                rxq->qpages[i] = NULL;
            }
        }
    }
    for (q = 0; q < NKL_NRXQ; q++)
        page_pool_destroy(priv->rxq[q].pool);
    for (q = 0; q < NKL_NRXQ; q++) {
        dma_free_coherent(dev, NKL_RX_RING * 16, priv->rxq[q].sq,
                          priv->rxq[q].sq_dma);
        dma_free_coherent(dev, NKL_RX_RING * 16, priv->rxq[q].cq,
                          priv->rxq[q].cq_dma);
    }
    dma_free_coherent(dev, 64, priv->shadow_page, priv->shadow_page_dma);
    return 0;
}

static const struct of_device_id nkl_nic_of_match[] = {
    { .compatible = "nickel,nkl-nic" },
    { }
};
MODULE_DEVICE_TABLE(of, nkl_nic_of_match);

static struct platform_driver nkl_nic_driver = {
    .probe = nkl_nic_probe,
    .remove = nkl_nic_remove,
    .driver = {
        .name = "nkl-nic",
        .of_match_table = nkl_nic_of_match,
        .pm = &nkl_pm_ops,
    },
};
module_platform_driver(nkl_nic_driver);

MODULE_DESCRIPTION("simple-nic NIC netdev driver (KR260)");
MODULE_LICENSE("GPL");
