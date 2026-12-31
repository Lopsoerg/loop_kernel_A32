/* Normal SD MQ request preparation. No queue registration, callbacks, card I/O or
 * exported kernel symbol. Caller owns rq+card and a PAGE_SIZE private buffer;
 * non-sleeping copy runs after target verification, before any host command.
 * partition bounds must be trusted from a separate verified-media policy,
 * not supplied by a filesystem or inferred from an arbitrary partition table.
 */
#include <linux/blkdev.h>
#include <linux/highmem.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/string.h>
#include "card.h"
#include "mq-pilot.h"

int a32_sd_mq_prepare_public_payload(struct mmc_card *card,
 const struct request_queue *authorized_queue, struct gendisk *authorized_disk,
 struct request *rq, sector_t first, sector_t sectors, void *stage,
 size_t stage_bytes, unsigned int *out_sectors)
{
 struct req_iterator iter;
 struct bio_vec vec;
 struct bio *bio;
 sector_t pos, cap;
 unsigned int bytes, n, copied = 0, bio_bytes = 0;

 if (!out_sectors) return -EINVAL;
 *out_sectors = 0;
 if (!card || !card->host || !mmc_card_sd(card) ||
     (card->host->caps & MMC_CAP_NONREMOVABLE) || mmc_card_blockaddr(card) ||
     !(card->csd.cmdclass & CCC_BLOCK_WRITE) || !authorized_queue ||
     !authorized_disk || authorized_disk->queue != authorized_queue ||
     !rq || rq->q != authorized_queue || rq->rq_disk != authorized_disk ||
     !rq->bio || !stage || !IS_ALIGNED((unsigned long)stage, 4))
  return -EINVAL;
 if (mmc_card_readonly(card) || !mmc_card_a32_pilot(card) ||
     mmc_pilot_select(card) != 1) return -EROFS;
 if (req_op(rq) != REQ_OP_WRITE || (rq->cmd_flags & (REQ_PREFLUSH | REQ_FUA)))
  return -EOPNOTSUPP;
 bytes = blk_rq_bytes(rq); pos = blk_rq_pos(rq); cap = get_capacity(authorized_disk);
 if (!bytes || bytes > PAGE_SIZE || bytes > stage_bytes || (bytes & 511))
  return -EINVAL;
 n = bytes >> 9;
 if (!first || first >= cap || !sectors || sectors > cap-first ||
     pos < first || pos-first >= sectors || n > sectors-(pos-first) ||
     pos > (U32_MAX >> 9) || n-1 > (U32_MAX >> 9)-pos)
  return -ERANGE;
 __rq_for_each_bio(bio, rq) {
  if (!bio->bi_iter.bi_size || (bio->bi_iter.bi_size & 511) ||
      bio->bi_iter.bi_size > bytes-bio_bytes ||
      bio->bi_iter.bi_sector != pos + (bio_bytes >> 9)) return -EINVAL;
  bio_bytes += bio->bi_iter.bi_size;
  if (bio_op(bio) != REQ_OP_WRITE || bio->bi_disk != authorized_disk ||
      bio->bi_partno || bio_integrity(bio) ||
      (bio->bi_opf & (REQ_FUA | REQ_PREFLUSH))) return -EOPNOTSUPP;
#ifdef CONFIG_BLK_INLINE_ENCRYPTION
  if (bio->bi_crypt_context) return -EOPNOTSUPP;
#endif
#ifdef CONFIG_MTK_HW_FDE
  if (bio->bi_hw_fde) return -EOPNOTSUPP;
#endif
 }
 if (bio_bytes != bytes) return -EINVAL;
 rq_for_each_segment(vec, rq, iter) {
  if (!vec.bv_page || !vec.bv_len || vec.bv_len > bytes-copied ||
      vec.bv_offset >= PAGE_SIZE || vec.bv_len > PAGE_SIZE-vec.bv_offset)
   return -EINVAL;
  copied += vec.bv_len;
 }
 if (copied != bytes) return -EINVAL;
 copied = 0;
 rq_for_each_segment(vec, rq, iter) {
  void *map = kmap_atomic(vec.bv_page);
  memcpy((u8 *)stage+copied, (u8 *)map+vec.bv_offset, vec.bv_len);
  kunmap_atomic(map); copied += vec.bv_len;
 }
 *out_sectors = n;
 return 0;
}
