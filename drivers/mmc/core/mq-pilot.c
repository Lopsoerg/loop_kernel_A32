// SPDX-License-Identifier: GPL-2.0
/*
 * First A32 blk-mq endpoint: exactly one explicitly selected, disposable
 * removable SD card, reads only.  Derived from the one-hctx, blocking
 * A145R (MT6768) queue. The A32 host backend issues individual CMD17s.
 */
#include <linux/bio.h>
#include <linux/delay.h>
#include <linux/pm_runtime.h>
#include <linux/highmem.h>
#include <linux/module.h>
#include <linux/mmc/card.h>
#include <linux/mmc/mtk-mq-pio.h>
#include <linux/slab.h>
#include "card.h"
#include "mq-pilot.h"
#include "mq-terminal.h"
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_RW
#include "core.h"
#include <linux/mmc/a32-public-owner.h>
#endif

#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "mmcblk."
static char sd_pilot_cid[33] = CONFIG_MMC_A32_MQ_PILOT_CID;
module_param_string(sd_pilot_cid, sd_pilot_cid, sizeof(sd_pilot_cid), 0400);
MODULE_PARM_DESC(sd_pilot_cid, "Exact disposable external SD CID for read-only A32 blk-mq pilot");

/* Block freeze/suspend and remove are serialized by the device core. */
enum pilot_mode { PILOT_OPEN, PILOT_PAUSING, PILOT_DYING };
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
struct mmc_a32_scratch;
#endif

struct mmc_a32_pilot {
	struct blk_mq_tag_set set;
	struct mmc_mq_claim claim;
	struct mmc_mq_terminal term;
	struct mmc_queue *mq;
	/* Single active claim owns this lowmem staging page across all sectors. */
	u8 *stage;
	enum pilot_mode mode;
	bool quarantined;
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_RW
 struct gendisk *public_disk;
#endif
	bool media_failed; /* no further I/O until a new card instance */
#ifdef CONFIG_MMC_A32_SD_WRITE_PILOT
	bool write_registered;
#endif
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	struct mmc_a32_scratch *scratch;
#endif
};

int mmc_pilot_select(struct mmc_card *card)
{
	char cid[33];

	BUILD_BUG_ON(sizeof(CONFIG_MMC_A32_MQ_PILOT_CID) > sizeof(sd_pilot_cid));
	if (!sd_pilot_cid[0] || !card || !card->host || !mmc_card_sd(card) ||
	    (card->host->caps & MMC_CAP_NONREMOVABLE))
		return 0;
	snprintf(cid, sizeof(cid), "%08x%08x%08x%08x", card->raw_cid[0],
		 card->raw_cid[1], card->raw_cid[2], card->raw_cid[3]);
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_RW
	if (sizeof(CONFIG_MMC_A32_SD_MQ_PUBLIC_CID) != sizeof(cid) ||
	    strcasecmp(cid, CONFIG_MMC_A32_SD_MQ_PUBLIC_CID))
		return 0;
#endif
	if (strnlen(sd_pilot_cid, sizeof(sd_pilot_cid)) != 32 ||
	    strcasecmp(sd_pilot_cid, cid))
		return 0;
	/* A selected but unsupported card must not fall back to a writable disk. */
	if (!msdc_mq_pio_eligible(card))
		return -EOPNOTSUPP;
	return 1;
}

static void pilot_kick(void *data)
{
	struct mmc_a32_pilot *p = data;

	if (READ_ONCE(p->mode) == PILOT_OPEN && !READ_ONCE(p->quarantined))
		blk_mq_run_hw_queues(p->mq->queue, true);
}

/* Validate the whole bio chain and every target range before issuing CMD17. */
static bool pilot_request_ok(struct request *rq, struct mmc_card *card)
{
	struct bio *bio;
	struct bio_vec v;
	struct req_iterator it;
	unsigned int left = blk_rq_bytes(rq);
	sector_t pos = blk_rq_pos(rq), n = left >> 9, cap, max_lba;

	if (req_op(rq) != REQ_OP_READ || !rq->rq_disk || !rq->bio ||
	    !left || left > PAGE_SIZE || (left & 511) ||
	    (rq->cmd_flags & (REQ_PREFLUSH | REQ_FUA)))
		return false;
	cap = get_capacity(rq->rq_disk);
	max_lba = mmc_card_blockaddr(card) ? U32_MAX : (U32_MAX >> 9);
	if (pos >= cap || n > cap - pos || pos > max_lba ||
	    n - 1 > max_lba - pos)
		return false;
	__rq_for_each_bio(bio, rq) {
		if (bio_op(bio) != REQ_OP_READ || bio_integrity(bio))
			return false;
#ifdef CONFIG_BLK_INLINE_ENCRYPTION
		if (bio->bi_crypt_context)
			return false;
#endif
#ifdef CONFIG_MTK_HW_FDE
		if (bio->bi_hw_fde)
			return false;
#endif
	}
	rq_for_each_segment(v, rq, it) {
		if (!v.bv_page || !v.bv_len || v.bv_len > left ||
		    v.bv_offset >= PAGE_SIZE || v.bv_len > PAGE_SIZE - v.bv_offset)
			return false;
		left -= v.bv_len;
	}
	return !left;
}

static void pilot_copy_read(struct request *rq, const u8 *src)
{
	struct bio_vec v;
	struct req_iterator it;

	rq_for_each_segment(v, rq, it) {
		void *base = kmap_atomic(v.bv_page);

		memcpy((u8 *)base + v.bv_offset, src, v.bv_len);
		kunmap_atomic(base);
		flush_dcache_page(v.bv_page);
		src += v.bv_len;
	}
}

static struct mmc_a32_pilot *pilot_of(struct request_queue *q)
{
	return q->tag_set->driver_data;
}

static void pilot_publish(struct request *rq)
{
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	if (req_op(rq) != REQ_OP_READ)
		return;
#endif
	pilot_copy_read(rq, pilot_of(rq->q)->stage);
}

#if defined(CONFIG_MMC_A32_SD_MQ_WRITE_PILOT) && !defined(CONFIG_MMC_A32_SD_MQ_PUBLIC_RW)
static void pilot_scratch_wake_fence(struct mmc_a32_pilot *p);
#endif

static void pilot_fence(struct mmc_a32_pilot *p)
{
	WRITE_ONCE(p->quarantined, true);
	mmc_mq_claim_stop_begin(&p->claim);
#if defined(CONFIG_MMC_A32_SD_MQ_WRITE_PILOT) && !defined(CONFIG_MMC_A32_SD_MQ_PUBLIC_RW)
	pilot_scratch_wake_fence(p);
#endif
	pr_err_ratelimited("mmc: external SD MQ pilot fenced; cold restart required\n");
}

/* Wait only before acceptance, never holding a card/host claim. In this
 * vendor 4.14 tree the system PM notifier requests a normal card scan on
 * every wake. The scan itself needs the same host claim as this queue.
 */
enum pilot_gate { GATE_READY, GATE_RESCAN, GATE_PAUSE, GATE_DEAD
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_PM_DRAIN
	, GATE_PM_CLOSED
#endif
};

static enum pilot_gate pilot_admission(struct mmc_a32_pilot *p)
{
	struct mmc_card *card = p->mq->card;
	struct mmc_host *h = card->host;
	enum pilot_mode mode = READ_ONCE(p->mode);

	if (mode == PILOT_DYING || READ_ONCE(p->quarantined) ||
	    READ_ONCE(p->media_failed) || mmc_card_removed(card) ||
	    READ_ONCE(h->card) != card || READ_ONCE(h->trigger_card_event))
		return GATE_DEAD;
	if (mode == PILOT_PAUSING)
		return GATE_PAUSE;
	if (smp_load_acquire(&h->rescan_disable) || READ_ONCE(h->detect_change) ||
	    (IS_ENABLED(CONFIG_PM) && (!pm_runtime_enabled(&card->dev) ||
				       !pm_runtime_enabled(mmc_dev(h)))))
		return GATE_RESCAN;
	return GATE_READY;
}

#if defined(CONFIG_MMC_A32_SD_WRITE_PILOT) && !defined(CONFIG_MMC_A32_SD_MQ_PUBLIC_RW)
#include "mq-write-test.inc"
#else
static inline void pilot_write_unregister(struct mmc_a32_pilot *p,
					  struct gendisk *disk) { }
#endif

#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_RW
/* No private arm, disk, or receipt exists in public builds. The shared
 * core stop/PM hooks still close admission; public PM has its own receipt. */
void mmc_a32_scratch_close_epoch_locked(struct mmc_host *host)
{
	lockdep_assert_held(&host->lock);
}
int mmc_a32_scratch_pm_wait(struct mmc_host *host, bool shutdown)
{
	return 0;
}
static blk_status_t public_finish_started(struct mmc_a32_pilot *, struct request *, struct gendisk *, u64);
static void public_pm_release(void *, u64, int);
static void public_pm_fence(struct mmc_host *, u64);
int mmc_a32_public_pm_wait(struct mmc_host *h);
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_PM_DRAIN
static int public_pm_accept(struct mmc_a32_pilot *, u64);
static bool public_pm_admission_closed(struct mmc_host *);
#endif


void mmc_pilot_public_bind(struct mmc_queue *mq, struct gendisk *disk)
{
 pilot_of(mq->queue)->public_disk=disk;
}
#endif
static inline enum pilot_gate pilot_request_gate(struct mmc_a32_pilot *p)
{
	enum pilot_gate gate = pilot_admission(p);
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_PM_DRAIN
	/* Teardown must drain queued requests as errors, including while
	 * the selected host's temporary PM admission gate is closed. */
	if (gate == GATE_DEAD || blk_queue_dying(p->mq->queue))
		return GATE_DEAD;
	if (public_pm_admission_closed(p->mq->card->host)) {
		if (pilot_admission(p) == GATE_DEAD || blk_queue_dying(p->mq->queue))
			return GATE_DEAD;
		return GATE_PM_CLOSED;
	}
#endif
	return gate;
}

#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_PM_DRAIN
/* queue_rq owns the hardware context. A PM-only rejection may occur with
 * no accepted tags, so SCHED_RESTART need not have a completion to kick
 * dispatch. Use the stock asynchronous hctx work, never a retained pointer.
 * If admission already reopened, still arrange a retry of this request. */
static blk_status_t pilot_pm_resource(struct mmc_a32_pilot *p,
				     struct blk_mq_hw_ctx *hctx)
{
	if (pilot_request_gate(p) == GATE_DEAD)
		return BLK_STS_IOERR;
	blk_mq_delay_run_hw_queue(hctx, 20);
	return BLK_STS_RESOURCE;
}
#endif
static blk_status_t pilot_queue_rq(struct blk_mq_hw_ctx *hctx,
				   const struct blk_mq_queue_data *bd)
{
	struct request *rq = bd->rq;
	struct mmc_a32_pilot *p = pilot_of(hctx->queue);
	unsigned int done = 0, size = blk_rq_bytes(rq);
	u64 token;
	unsigned long until = jiffies + msecs_to_jiffies(3000);
	struct mmc_card *card = p->mq->card;
	enum pilot_gate gate;
	int ret;
	bool retired;
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_RW
	bool public_write=req_op(rq)==REQ_OP_WRITE;
	if(public_write && (!p->public_disk || rq->rq_disk!=p->public_disk ||
	    !rq->bio || !size || size>PAGE_SIZE || (size&511)))
		return BLK_STS_IOERR;
	else if(!public_write && !pilot_request_ok(rq,card))
		return BLK_STS_IOERR;
#else
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	if (req_op(rq) == REQ_OP_WRITE)
		return pilot_scratch_queue_rq(p, rq);
	/* A private scratch arm is exclusive; no normal read is admitted
	 * behind the armed writer, and no private scratch READ may map to
	 * ordinary physical LBA zero.
	 */
	if (pilot_scratch_blocks_read(p, rq))
		return BLK_STS_IOERR;
#endif
	if (!pilot_request_ok(rq, card))
		return BLK_STS_IOERR;
#endif
wait_without_claim:
	while ((gate = pilot_request_gate(p)) == GATE_RESCAN) {
		if (time_after_eq(jiffies, until)) {
			dev_warn_ratelimited(&card->dev,
				"RO MQ: pre-issue rescan/PM wait expired; no command\n");
			return BLK_STS_IOERR;
		}
		/* BLOCKING hctx. No owned tag timer, host claim or port lock. */
		msleep(20);
	}
	if (gate == GATE_DEAD)
		return BLK_STS_IOERR;
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_PM_DRAIN
	if (gate == GATE_PM_CLOSED)
		return pilot_pm_resource(p, hctx);
#endif
	if (gate == GATE_PAUSE)
		return BLK_STS_RESOURCE;

	ret = mmc_mq_claim_begin(&p->claim, &token);
	if (ret) {
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_PM_DRAIN
		gate = pilot_request_gate(p);
		if (gate == GATE_DEAD)
			return BLK_STS_IOERR;
		if (gate == GATE_PM_CLOSED && (ret == -EAGAIN || ret == -EACCES))
			return pilot_pm_resource(p, hctx);
#endif
		if (ret == -EAGAIN || READ_ONCE(p->mode) == PILOT_PAUSING)
			return BLK_STS_RESOURCE;
		/* This tree's rpm_resume returns EACCES for disable_depth;
		 * rpm_callback maps an actual callback EACCES to EIO. With no
		 * claim/command yet, retry even if PM re-enabled since get().
		 */
		if (ret == -EACCES && time_before(jiffies, until)) {
			msleep(20);
			goto wait_without_claim;
		}
		dev_warn_ratelimited(&card->dev,
			"RO MQ: claim failed before I/O: %d\n", ret);
		return BLK_STS_IOERR;
	}
	/* Close the race with suspend/scan during sleepable PM/host acquisition.
	 * End the token first; a pending rescan must be able to take the host.
	 */
	gate = pilot_request_gate(p);
	if (gate != GATE_READY || mmc_card_suspended(card)) {
		if (WARN_ON_ONCE(mmc_mq_claim_end(&p->claim, token))) {
			pilot_fence(p);
			return BLK_STS_IOERR;
		}
		if (gate == GATE_RESCAN && time_before(jiffies, until))
			goto wait_without_claim;
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_PM_DRAIN
		if (gate == GATE_PM_CLOSED)
			return pilot_pm_resource(p, hctx);
#endif
		if (gate == GATE_PAUSE)
			return BLK_STS_RESOURCE;
		dev_warn_ratelimited(&card->dev,
			"RO MQ: card no longer ready after claim; no command\n");
		return BLK_STS_IOERR;
	}
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_PM_DRAIN
	if (public_write) {
		ret = public_pm_accept(p, token);
		if (ret) {
			if (WARN_ON_ONCE(mmc_mq_claim_end(&p->claim, token))) {
				public_pm_fence(card->host, token);
				pilot_fence(p);
				return BLK_STS_IOERR;
			}
			if (ret == -EINPROGRESS)
				return pilot_pm_resource(p, hctx);
			return ret == -EAGAIN ? BLK_STS_RESOURCE : BLK_STS_IOERR;
		}
	}
#endif
	if (WARN_ON_ONCE(mmc_mq_terminal_arm(&p->term, rq, token))) {
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_PM_DRAIN
		if (public_write)
			public_pm_fence(card->host, token);
#endif
		pilot_fence(p);
		/* No controller request started; this request may be returned. */
		return BLK_STS_IOERR;
	}
	WRITE_ONCE(*(u64 *)blk_mq_rq_to_pdu(rq), token);
	blk_mq_start_request(rq);
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_RW
	if(public_write) return public_finish_started(p,rq,p->public_disk,token);
#endif
	while (done < size) {
		retired = false;
		if (READ_ONCE(p->mode) == PILOT_DYING ||
		    mmc_card_removed(p->mq->card)) {
			ret = -ENOMEDIUM;
			break;
		}
		if (READ_ONCE(p->term.state) != MMC_TERM_LIVE) {
			ret = -ETIMEDOUT;
			break;
		}
		ret = msdc_mq_pio_read(p->mq->card, (u32)(blk_rq_pos(rq) +
				       (done >> 9)), p->stage + done, &retired);
		if (unlikely(!retired)) {
			/* Never retire/reuse the tag, bounce or card/host claim. */
			pilot_fence(p);
			return BLK_STS_OK;
		}
		if (ret) {
			/* Rescan before issue (EAGAIN), or after a proven-good,
			 * directly retired command (ESTALE). Neither is a media
			 * failure. We do not expose even earlier staged sectors.
			 */
			if (ret == -EAGAIN || ret == -ESTALE) {
				dev_warn_ratelimited(&card->dev,
					"RO MQ: rescan interrupted sector %llu: %d\n",
					(unsigned long long)blk_rq_pos(rq) + (done >> 9),
					ret);
			} else {
				/* Serialized claim makes this a once-per-card event;
				 * transient messages cannot consume its log budget.
				 */
				WRITE_ONCE(p->media_failed, true);
				dev_err(&card->dev,
					"RO MQ: first media failure, sector %llu, completed %u/%u, errno %d\n",
					(unsigned long long)blk_rq_pos(rq) + (done >> 9),
					done, size, ret);
			}
			break;
		}
		if (READ_ONCE(p->mode) == PILOT_DYING ||
		    mmc_card_removed(p->mq->card)) {
			ret = -ENOMEDIUM;
			break;
		}
		done += 512;
	}
	/* May queue completion immediately. No rq or stage access afterwards. */
	if (WARN_ON_ONCE(mmc_mq_terminal_retire(&p->term, rq, token,
			(ret == -EAGAIN || ret == -ESTALE) ? BLK_STS_AGAIN :
			(ret ? BLK_STS_IOERR : BLK_STS_OK), ret ? 0 : done)))
		pilot_fence(p);
	return BLK_STS_OK;
}

static enum blk_eh_timer_return pilot_timeout(struct request *rq, bool reserved)
{
	struct mmc_a32_pilot *p = pilot_of(rq->q);
	u64 token = READ_ONCE(*(u64 *)blk_mq_rq_to_pdu(rq));

	return mmc_mq_terminal_timeout(&p->term, rq, token);
}

static void pilot_complete(struct request *rq)
{
	struct mmc_a32_pilot *p = pilot_of(rq->q);
	u64 token = READ_ONCE(*(u64 *)blk_mq_rq_to_pdu(rq));

	mmc_mq_terminal_complete(&p->term, rq, token);
}

static const struct blk_mq_ops pilot_ops = {
	.queue_rq = pilot_queue_rq,
	.complete = pilot_complete,
	.timeout = pilot_timeout,
};

bool mmc_pilot_disk(struct mmc_queue *mq)
{
	return mq->queue && mq->queue->mq_ops == &pilot_ops;
}

int mmc_pilot_init(struct mmc_queue *mq)
{
	struct mmc_a32_pilot *p;
	struct request_queue *q;
	int ret;

	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->stage = (u8 *)__get_free_page(GFP_KERNEL);
	if (!p->stage) {
		ret = -ENOMEM;
		goto free_p;
	}
	p->mq = mq;
	ret = mmc_mq_claim_init(&p->claim, mq->card, true, pilot_kick, p);
	if (ret)
		goto free_stage;
	mmc_mq_terminal_init(&p->term, &p->claim);
	p->term.publish = pilot_publish;
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_RW
	p->claim.released = public_pm_release;
#else
	p->claim.released = pilot_scratch_released;
#endif
#endif
	p->set.ops = &pilot_ops;
	p->set.queue_depth = 16; /* software tags, one hardware transfer */
	p->set.nr_hw_queues = 1;
	p->set.cmd_size = sizeof(u64);
	p->set.numa_node = NUMA_NO_NODE;
	p->set.flags = BLK_MQ_F_BLOCKING;
	p->set.driver_data = p;
	ret = blk_mq_alloc_tag_set(&p->set);
	if (ret)
		goto free_stage;
	q = blk_mq_init_queue(&p->set);
	if (IS_ERR(q)) {
		ret = PTR_ERR(q);
		goto free_set;
	}
	mq->queue = q;
	q->queuedata = mq; /* retain the A32 MMC queue's private-data ABI */
	/* PAGE_SIZE is 4.14's minimum. Transfer up to one page as CMD17s. */
	blk_queue_logical_block_size(q, 512);
	blk_queue_max_hw_sectors(q, PAGE_SIZE >> 9);
	blk_queue_max_segment_size(q, PAGE_SIZE);
	blk_queue_max_segments(q, PAGE_SIZE >> 9);
	blk_queue_write_cache(q, false, false);
	blk_queue_rq_timeout(q, 30 * HZ);
	q->backing_dev_info->ra_pages = 0;
	queue_flag_set_unlocked(QUEUE_FLAG_NONROT, q);
	queue_flag_clear_unlocked(QUEUE_FLAG_ADD_RANDOM, q);
	return 0;
free_set:
	blk_mq_free_tag_set(&p->set);
free_stage:
	free_page((unsigned long)p->stage);
free_p:
	kfree(p);
	return ret;
}

/* All accepted commands are issued synchronously under blocking hctx SRCU. */
int mmc_pilot_pause(struct mmc_queue *mq)
{
	struct mmc_a32_pilot *p = pilot_of(mq->queue);
	int ret;

	if (READ_ONCE(p->quarantined))
		return -EIO;
	if (READ_ONCE(p->mode) == PILOT_PAUSING)
		return 0;
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	/* Close pending arms and drain any committed write, independently
	 * of the sysfs caller; a quarantined device vetoes suspend.
	 */
	#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_RW
	ret = mmc_a32_public_pm_wait(p->mq->card->host);
#else
	ret = pilot_scratch_pause(p);
#endif
	if (ret)
		return ret;
#endif
	WRITE_ONCE(p->mode, PILOT_PAUSING);
	mmc_mq_claim_stop_begin(&p->claim);
	blk_mq_quiesce_queue(mq->queue);
	if (READ_ONCE(p->quarantined))
		return -EIO;
	ret = mmc_mq_claim_drain(&p->claim);
	if (!ret)
		ret = mmc_mq_terminal_drain(&p->term);
	if (ret)
		pilot_fence(p);
	return ret;
}

#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
void mmc_pilot_shutdown(struct mmc_queue *mq)
{
	struct mmc_a32_pilot *p = pilot_of(mq->queue);

	if (mmc_pilot_pause(mq)) {
		pilot_fence(p);
		/* Cannot report veto from a void bus shutdown. Do not allow
		 * power-down on unproven hardware retirement.
		 */
		#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_RW
		public_pm_fence(p->mq->card->host, 0);
#else
		wait_event(p->claim.drain, !READ_ONCE(p->quarantined));
#endif
	}
}
#endif

void mmc_pilot_resume(struct mmc_queue *mq)
{
	struct mmc_a32_pilot *p = pilot_of(mq->queue);

	if (READ_ONCE(p->quarantined) || READ_ONCE(p->mode) != PILOT_PAUSING)
		return;
	if (WARN_ON_ONCE(mmc_mq_claim_restart(&p->claim))) {
		pilot_fence(p);
		return;
	}
	WRITE_ONCE(p->mode, PILOT_OPEN);
	blk_mq_unquiesce_queue(mq->queue);
#if defined(CONFIG_MMC_A32_SD_MQ_WRITE_PILOT) && !defined(CONFIG_MMC_A32_SD_MQ_PUBLIC_RW)
	pilot_scratch_resume(p);
#endif
}

/* Called in process context, before card PM is disabled. */
void mmc_pilot_remove(struct mmc_queue *mq, struct gendisk *disk)
{
	struct mmc_a32_pilot *p = pilot_of(mq->queue);
	struct request_queue *q = mq->queue;
	int ret;

	WRITE_ONCE(p->mode, PILOT_DYING);
	mmc_mq_claim_stop_begin(&p->claim);
	/* Stop admission before waiting out any private active writer. */
	pilot_write_unregister(p, disk);
	blk_mq_quiesce_queue(q);
	/*
	 * If host retirement is unknowable, do not return from detach or free
	 * live storage under a controller. Removable pilot ONLY; cold restart
	 * required on the explicit quarantine path.
	 */
	ret = mmc_mq_claim_drain(&p->claim);
	if (!ret)
		ret = mmc_mq_terminal_drain(&p->term);
	if (WARN_ON_ONCE(ret)) {
		pilot_fence(p);
		wait_event(p->claim.drain, !READ_ONCE(p->quarantined));
	}
	/* Dispatch queued, not-started requests with IOERR before freeze. */
	blk_set_queue_dying(q);
	blk_mq_unquiesce_queue(q);
	if (disk->flags & GENHD_FL_UP)
		del_gendisk(disk);
	blk_cleanup_queue(q);
#if defined(CONFIG_MMC_A32_SD_MQ_WRITE_PILOT) && !defined(CONFIG_MMC_A32_SD_MQ_PUBLIC_RW)
	/* Private unregistered disk owns one additional queue ref and
	 * must outlive even a rejected request's final part0 accounting.
	 */
	pilot_scratch_cleanup(p);
#endif
	blk_mq_free_tag_set(&p->set);
	free_page((unsigned long)p->stage);
	mq->queue = NULL;
	mq->card = NULL;
	kfree(p);
}


#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_RW
/* Disconnected queue dispatch draft: no queue_rq registration, no boot
 * gate. The claim serializes all staged data; host+terminal locks reproduce
 * the existing exact tag/command issue critical section.
 * The PM receipt handoff and partial completion API are still unqualified.
 */
/* One selected physical host, persistent until terminal/claim release.
 * WAIT cannot become DONE merely from a card command completion.
 * UNKNOWN is sticky and denies all further admission. */
enum public_pm_state { PUBLIC_IDLE, PUBLIC_WAIT, PUBLIC_DONE, PUBLIC_UNKNOWN };
static struct mmc_host *public_pm_host;
static u64 public_pm_token;
static enum public_pm_state public_pm_receipt;
static DECLARE_WAIT_QUEUE_HEAD(public_pm_wq);
static enum public_pm_state public_pm_read(struct mmc_host *h)
{
 unsigned long f;
 enum public_pm_state st;
 spin_lock_irqsave(&h->lock,f);
 st=READ_ONCE(public_pm_host)==h ? public_pm_receipt : PUBLIC_IDLE;
 spin_unlock_irqrestore(&h->lock,f);
 return st;
}
int mmc_a32_public_pm_wait(struct mmc_host *h)
{
 if (!wait_event_timeout(public_pm_wq, public_pm_read(h)!=PUBLIC_WAIT,
                         5*HZ))
  return -EBUSY;
 return public_pm_read(h)==PUBLIC_UNKNOWN ? -EBUSY : 0;
}
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_PM_DRAIN
/* Selected physical slot only, serialized with accept by host->lock.
 * A system PM notifier does not close rescan while an accepted write owns
 * the receipt. The gate is not a wake-lock; timeout vetoes suspend. */
static struct mmc_host *public_pm_closed;

static bool public_pm_admission_closed(struct mmc_host *h)
{
	unsigned long flags;
	bool closed;

	spin_lock_irqsave(&h->lock, flags);
	closed = READ_ONCE(public_pm_closed) == h;
	spin_unlock_irqrestore(&h->lock, flags);
	return closed;
}

void mmc_a32_public_pm_open_locked(struct mmc_host *h)
{
	lockdep_assert_held(&h->lock);
	if (READ_ONCE(public_pm_closed) == h)
		WRITE_ONCE(public_pm_closed, NULL);
}

int mmc_a32_public_pm_prepare(struct mmc_host *h)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&h->lock, flags);
	if (!mmc_a32_pilot_host_selected(h)) {
		spin_unlock_irqrestore(&h->lock, flags);
		return 0;
	}
	WRITE_ONCE(public_pm_closed, h);
	spin_unlock_irqrestore(&h->lock, flags);
	ret = mmc_a32_public_pm_wait(h);
	if (ret) {
		spin_lock_irqsave(&h->lock, flags);
		mmc_a32_public_pm_open_locked(h);
		spin_unlock_irqrestore(&h->lock, flags);
	}
	return ret;
}

/* Claim and both PM pins are owned; no terminal/tag has been started.
 * PM_PREPARE cannot miss a write accepted through this critical section. */
static int public_pm_accept(struct mmc_a32_pilot *p, u64 token)
{
	struct mmc_card *card = p->mq->card;
	struct mmc_host *h = card->host;
	unsigned long flags;
	int ret = -EIO;

	spin_lock_irqsave(&h->lock, flags);
	if (!token || !mmc_a32_pilot_host_selected(h) ||
	    !mmc_a32_write_ctx_locked(h, &p->claim.ctx) ||
	    h->card != card || mmc_card_removed(card) ||
	    h->trigger_card_event || mmc_card_suspended(card) ||
	    p->quarantined || p->media_failed || p->mode == PILOT_DYING ||
	    blk_queue_dying(p->mq->queue) ||
	    (public_pm_host && public_pm_host != h) ||
	    public_pm_receipt == PUBLIC_UNKNOWN ||
	    public_pm_receipt == PUBLIC_WAIT)
		goto out;
	if (READ_ONCE(public_pm_closed) == h) {
		ret = -EINPROGRESS; /* PM-only rejection, no command/tag started */
		goto out;
	}
	if (h->rescan_disable || h->detect_change || p->mode == PILOT_PAUSING) {
		ret = -EAGAIN;
		goto out;
	}
	public_pm_host = h;
	public_pm_token = token;
	public_pm_receipt = PUBLIC_WAIT;
	ret = 0;
out:
	spin_unlock_irqrestore(&h->lock, flags);
	return ret;
}
#endif

static void public_pm_fence(struct mmc_host *h, u64 token)
{
 unsigned long f;
 spin_lock_irqsave(&h->lock,f);
 public_pm_host=h;public_pm_token=token;public_pm_receipt=PUBLIC_UNKNOWN;
 spin_unlock_irqrestore(&h->lock,f);
 wake_up_all(&public_pm_wq);
}
static void __used public_pm_release(void *data, u64 token,int err)
{
 struct mmc_a32_pilot *p=data;
 struct mmc_host *h=p->mq->card->host;
 unsigned long f;
 spin_lock_irqsave(&h->lock,f);
 if(public_pm_host==h && public_pm_token==token &&
    public_pm_receipt==PUBLIC_WAIT)
  public_pm_receipt=err?PUBLIC_UNKNOWN:PUBLIC_DONE;
 spin_unlock_irqrestore(&h->lock,f);
 wake_up_all(&public_pm_wq);
}
struct public_write_txn {
 struct mmc_a32_pilot *p;
 struct request *rq;
 struct task_struct *task;
 u64 token;
 u32 sector;
 bool issued;
 bool paused_before_issue;
};
static bool public_owner_locked(struct public_write_txn *t,
				struct mmc_card *card, u32 sector, bool pre)
{
 struct mmc_a32_pilot *p=t->p;
 struct mmc_host *h=card->host;
 /* Latch only a positively identified admission closure for this sector.
  * Other owner mismatches remain faults. Both host and terminal locks held.
  */
 if (pre && !t->issued && t->task == current && p->mq->card == card &&
     h->card == card && !mmc_card_removed(card) && t->sector == sector &&
     p->term.rq == t->rq && p->term.token == t->token &&
     mmc_a32_write_ctx_locked(h, &p->claim.ctx) &&
     !p->quarantined && !p->media_failed && !h->trigger_card_event &&
     (p->mode == PILOT_PAUSING || h->rescan_disable || h->detect_change ||
      p->term.state == MMC_TERM_TIMER_OWNED)) {
  t->paused_before_issue = true;
  return false;
 }
 return t->task == current && p->mq->card == card && t->sector == sector &&
  mmc_a32_write_ctx_locked(h, &p->claim.ctx) &&
  h->card == card && !mmc_card_removed(card) &&
  mmc_a32_pilot_host_selected(h) && !mmc_card_suspended(card) &&
  p->term.rq == t->rq && p->term.token == t->token &&
  (pre ? !t->issued && !h->rescan_disable && !h->detect_change &&
    !h->trigger_card_event && p->mode == PILOT_OPEN && !p->quarantined &&
    !p->media_failed && p->term.state == MMC_TERM_LIVE &&
    blk_mq_a32_write_window(t->rq) :
    t->issued && (p->term.state == MMC_TERM_LIVE ||
                  p->term.state == MMC_TERM_TIMER_OWNED));
}
static bool public_owner(void *ctx, struct mmc_card *card, u32 lba, bool pre)
{
 struct public_write_txn *t=ctx;
 unsigned long f;
 bool ok;
 spin_lock_irqsave(&card->host->lock,f);
 spin_lock(&t->p->term.lock);
 ok=public_owner_locked(t,card,lba,pre);
 spin_unlock(&t->p->term.lock);
 spin_unlock_irqrestore(&card->host->lock,f);
 return ok;
}
static bool public_commit(void *ctx, struct mmc_card *card,u32 lba,
                          void (*issue)(void *), void *arg)
{
 struct public_write_txn *t=ctx;
 unsigned long f;
 bool ok=false;
 spin_lock_irqsave(&card->host->lock,f);
 spin_lock(&t->p->term.lock);
 if (issue && public_owner_locked(t,card,lba,true) &&
#ifdef CONFIG_MMC_A32_SD_MQ_PUBLIC_PM_DRAIN
     public_pm_host==card->host && public_pm_receipt==PUBLIC_WAIT &&
     public_pm_token==t->token) {
#else
     (!public_pm_host || (public_pm_host==card->host &&
       (public_pm_receipt==PUBLIC_IDLE || public_pm_receipt==PUBLIC_DONE ||
        (public_pm_receipt==PUBLIC_WAIT && public_pm_token==t->token))))) {
#endif
  public_pm_host=card->host;public_pm_token=t->token;
  public_pm_receipt=PUBLIC_WAIT;
  t->issued=true;
  issue(arg);
  ok=true;
 }
 spin_unlock(&t->p->term.lock);
 spin_unlock_irqrestore(&card->host->lock,f);
 return ok;
}
extern int a32_sd_mq_prepare_public_payload(struct mmc_card *,
 const struct request_queue *, struct gendisk *, struct request *,
 sector_t, sector_t, void *, size_t, unsigned int *);
/* NOT wired: assumes existing terminal arm + started tag + verified media
 * partition. Owner callbacks authorize only that request/sector. Returns
 * status and prefix to a future terminal integration. Unknown programming
 * leaves claim/tag owned; caller MUST not retire on !retired.
 */
static int __used public_write_started(struct mmc_a32_pilot *p,
 struct request *rq, struct gendisk *disk, u64 token,
 unsigned int *confirmed_bytes, bool *retired)
{
 struct mmc_card *card=p->mq->card;
 unsigned int n,i;
 struct hd_struct *part;
 bool exact;
 int ret;
 *confirmed_bytes=0;
 *retired=true;
 part=disk_get_part(disk,1);
 if(!part) return -EROFS;
 exact=part->start_sect==2048 && part_nr_sects_read(part)==3860447;
 disk_put_part(part);
 if(!exact) return -EROFS;
 ret=a32_sd_mq_prepare_public_payload(card,p->mq->queue,disk,rq,2048,
    3860447,p->stage,PAGE_SIZE,&n);
 if(ret) return ret;
 for(i=0;i<n;i++){
  struct public_write_txn txn={.p=p,.rq=rq,.task=current,.token=token,
    .sector=(u32)blk_rq_pos(rq)+i};
  struct public_sector_owner owner={.context=&txn,.owned=public_owner,
    .commit=public_commit};
  /* Between sectors no new command is owed. Stop before entering the host
   * if suspend/rescan/timeout already won; never requeue the prefix. */
  if (!public_owner(&txn, card, txn.sector, true) && txn.paused_before_issue)
   return -ECANCELED;
  ret=public_mq_pio_write(card,txn.sector,p->stage+i*512,retired,&owner);
  if(!*retired){public_pm_fence(card->host,token);pilot_fence(p);return ret ? ret : -EIO;}
  if (ret) {
   /* -EPERM at owner entry, or -ECANCELED at the final commit gate.
    * No hardware error is masked: failed cleanup returns -EIO or
    * retired=false, and an issued command never takes this exception. */
   if (!(txn.paused_before_issue && !owner.issued && !txn.issued &&
         (ret == -EPERM || ret == -ECANCELED)))
    WRITE_ONCE(p->media_failed, true);
   return ret;
  }
  if(!owner.issued || !txn.issued){public_pm_fence(card->host,token);pilot_fence(p);*retired=false;return -EIO;}
  *confirmed_bytes+=512;
 }
 return 0;
}
/* Actual terminal integration after fully retired public dispatch. This
 * routine is disconnected; a later queue gate must acquire, arm/start and
 * pin claim/PM before entry, and install the matching release callback.
 */
static blk_status_t __used public_finish_started(struct mmc_a32_pilot *p,
 struct request *rq, struct gendisk *disk, u64 token)
{
 unsigned int prefix;
 bool retired;
 int ret=public_write_started(p,rq,disk,token,&prefix,&retired);
 if(!retired)
  return BLK_STS_OK; /* tag pinned; not success completion */
 if(mmc_mq_terminal_retire_write(&p->term,rq,token,
                     ret?BLK_STS_IOERR:BLK_STS_OK,prefix)) {
  public_pm_fence(p->mq->card->host,token);pilot_fence(p);
 }
 return BLK_STS_OK;
}

#endif /* MMC_A32_SD_MQ_PUBLIC_RW */
