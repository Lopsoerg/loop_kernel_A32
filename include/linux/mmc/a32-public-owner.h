#ifndef A32_PUBLIC_SECTOR_OWNER_H
#define A32_PUBLIC_SECTOR_OWNER_H
struct public_sector_owner {
 void *context;
 bool issued;
 bool (*owned)(void *, struct mmc_card *, u32, bool);
 bool (*commit)(void *, struct mmc_card *, u32, void (*)(void *), void *);
};
int public_mq_pio_write(struct mmc_card *, u32, const void *, bool *,
                         struct public_sector_owner *);
#endif
