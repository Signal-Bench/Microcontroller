/* Host unit test for src/sbb_dm.c.
 * Build+run: gcc -std=c11 -Wall -Wextra -Werror -I../src test_dm.c ../src/sbb_dm.c -o /tmp/test_dm && /tmp/test_dm
 * Test vector: SLUUAS7B §3.1 p.15 - block with checksum 0xE8 and Design Capacity
 * (subclass 82 offset 10) = 0x03E8; writing 1200 (0x04B0) must give checksum 0x1F. */
#include <stdio.h>
#include <string.h>
#include "sbb_dm.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

int main(void)
{
    uint8_t blk[SBB_DM_BLOCK_SIZE];
    memset(blk, 0, sizeof(blk));
    blk[10] = 0x03; blk[11] = 0xE8;            /* Design Capacity 1000, big-endian */
    /* pad so that the block checksum is 0xE8 like the TRM example: need sum == 0x17 */
    uint32_t sum = 0x03U + 0xE8U;              /* 0xEB */
    blk[0] = (uint8_t)((0x117U - sum) & 0xFFU); /* sum -> 0x117 -> low byte 0x17 */
    CHECK(sbb_dm_checksum(blk) == 0xE8);

    const sbb_dm_field_t f[] = {
        { 82, 10, 2, SBB_DM_ATTR_NONE, 1200 },
        { 82, 35, 2, SBB_DM_ATTR_LEARNED, -50 },  /* block 1, must be ignored for block 0 */
    };
    size_t n = 0;
    int ch = sbb_dm_patch_block(blk, 82, 0, f, 2, false, false, &n);
    CHECK(n == 1);
    CHECK(ch == 2);
    CHECK(blk[10] == 0x04 && blk[11] == 0xB0);
    CHECK(sbb_dm_checksum(blk) == 0x1F);       /* TRM: "For this example New_Csum is 0x1F" */
    CHECK(sbb_dm_patch_block(blk, 82, 0, f, 2, false, false, &n) == 0); /* idempotent */

    /* LEARNED in block 1: written when zero, kept when learned unless fresh POR */
    uint8_t b1[SBB_DM_BLOCK_SIZE];
    memset(b1, 0, sizeof(b1));
    CHECK(sbb_dm_patch_block(b1, 82, 1, f, 2, false, false, &n) == 2);
    CHECK(b1[3] == 0xFF && b1[4] == 0xCE);     /* -50 = 0xFFCE at offset 35 -> idx 3 */
    b1[3] = 0xFF; b1[4] = 0x9C;                /* gauge learned -100 */
    CHECK(sbb_dm_patch_block(b1, 82, 1, f, 2, false, false, &n) == 0);
    CHECK(b1[4] == 0x9C);
    CHECK(sbb_dm_patch_block(b1, 82, 1, f, 2, true, false, &n) == 1);
    CHECK(b1[4] == 0xCE);
    CHECK(sbb_dm_get(b1, 35, 2, true) == -50);

    /* Qmax seed (State offset 0, LEARNED|QMAX): 16384 in RAM, seed 12971 (950 of 1200 mAh).
     * Kept while learned (bit 0 set) or when only LEARNED; reseeded while unlearned. */
    const sbb_dm_field_t q[] = {
        { 82, 0, 2, SBB_DM_ATTR_LEARNED | SBB_DM_ATTR_QMAX, 12971 },
        { 82, 35, 2, SBB_DM_ATTR_LEARNED, -50 },
    };
    uint8_t qb[SBB_DM_BLOCK_SIZE];
    memset(qb, 0, sizeof(qb));
    qb[0] = 0x40; qb[1] = 0x00;                /* 16384 */
    CHECK(sbb_dm_patch_block(qb, 82, 0, q, 2, false, false, &n) == 0 && n == 1); /* learned: kept */
    CHECK(sbb_dm_patch_block(qb, 82, 0, q, 2, false, true, &n) == 2);            /* unlearned: reseed */
    CHECK(sbb_dm_get(qb, 0, 2, true) == 12971);
    CHECK(sbb_dm_patch_block(qb, 82, 0, q, 2, false, true, &n) == 0);            /* idempotent */
    /* qmax_unlearned does NOT reseed plain LEARNED fields (Avg I Last Run) */
    uint8_t qb1[SBB_DM_BLOCK_SIZE];
    memset(qb1, 0, sizeof(qb1));
    qb1[3] = 0xFF; qb1[4] = 0x9C;              /* learned -100 */
    CHECK(sbb_dm_patch_block(qb1, 82, 1, q, 2, false, true, &n) == 0 && qb1[4] == 0x9C);

    /* I1 negative */
    const sbb_dm_field_t g[] = { { 36, 5, 1, SBB_DM_ATTR_NONE, -1 } };
    uint8_t b2[SBB_DM_BLOCK_SIZE] = { 0 };
    CHECK(sbb_dm_patch_block(b2, 36, 0, g, 1, false, false, &n) == 1 && b2[5] == 0xFF);

    /* straddling field (State Sleep Current, offset 31, I2 = 10 = 0x000A):
     * MSB -> block 0 idx 31, LSB -> block 1 idx 0 */
    const sbb_dm_field_t st[] = { { 82, 31, 2, SBB_DM_ATTR_NONE, 10 } };
    uint8_t s0[SBB_DM_BLOCK_SIZE], s1[SBB_DM_BLOCK_SIZE];
    memset(s0, 0x55, sizeof(s0)); memset(s1, 0x55, sizeof(s1));
    CHECK(sbb_dm_patch_block(s0, 82, 0, st, 1, false, false, &n) == 1 && n == 1 && s0[31] == 0x00 && s0[30] == 0x55);
    CHECK(sbb_dm_patch_block(s1, 82, 1, st, 1, false, false, &n) == 1 && n == 1 && s1[0] == 0x0A && s1[1] == 0x55);
    /* malformed: LEARNED field straddling, and bad length */
    const sbb_dm_field_t bad[] = { { 80, 31, 2, SBB_DM_ATTR_LEARNED, 1 } };
    CHECK(sbb_dm_patch_block(b2, 80, 0, bad, 1, false, false, &n) == -1);
    const sbb_dm_field_t bad2[] = { { 80, 4, 3, SBB_DM_ATTR_NONE, 1 } };
    CHECK(sbb_dm_patch_block(b2, 80, 0, bad2, 1, false, false, &n) == -1);

    printf("%s (%d failures)\n", fails ? "FAILED" : "PASS", fails);
    return fails ? 1 : 0;
}
