/*
 * sbb_dm.c - BQ27411-G1 data-memory block patching and checksum (pure logic).
 * See sbb_dm.h for the format sources. Host unit test: test_host/test_dm.c.
 */
#include "sbb_dm.h"

uint8_t sbb_dm_checksum(const uint8_t blk[SBB_DM_BLOCK_SIZE])
{
    uint32_t sum = 0U;

    for (uint32_t i = 0U; i < SBB_DM_BLOCK_SIZE; i++) {
        sum += blk[i];
    }
    return (uint8_t)(0xFFU - (sum & 0xFFU));
}

int32_t sbb_dm_get(const uint8_t blk[SBB_DM_BLOCK_SIZE], uint8_t offset_in_subclass, uint8_t len,
                   bool is_signed)
{
    const uint32_t idx = (uint32_t)offset_in_subclass % SBB_DM_BLOCK_SIZE;
    int32_t v = 0;

    if ((len == 1U) && (idx < SBB_DM_BLOCK_SIZE)) {
        v = is_signed ? (int32_t)(int8_t)blk[idx] : (int32_t)blk[idx];
    } else if ((len == 2U) && ((idx + 1U) < SBB_DM_BLOCK_SIZE)) {
        const uint16_t u = (uint16_t)(((uint16_t)blk[idx] << 8) | (uint16_t)blk[idx + 1U]);
        v = is_signed ? (int32_t)(int16_t)u : (int32_t)u;
    } else {
        v = 0;
    }
    return v;
}

int sbb_dm_patch_block(uint8_t blk[SBB_DM_BLOCK_SIZE], uint8_t subclass, uint8_t block,
                       const sbb_dm_field_t *fields, size_t n_fields, bool fresh_por,
                       bool qmax_unlearned, size_t *n_fields_out)
{
    int changed = 0;
    size_t n_in_block = 0U;

    if ((blk == NULL) || (fields == NULL)) {
        return -1;
    }
    for (size_t i = 0U; i < n_fields; i++) {
        const sbb_dm_field_t *f = &fields[i];
        const uint32_t first_blk = (uint32_t)f->offset / SBB_DM_BLOCK_SIZE;
        const uint32_t last_blk = ((uint32_t)f->offset + f->len - 1U) / SBB_DM_BLOCK_SIZE;
        uint8_t enc[2];

        if ((f->len != 1U) && (f->len != 2U)) {
            return -1;
        }
        if ((f->subclass != subclass) || (block < first_blk) || (block > last_blk)) {
            continue;
        }
        n_in_block++;

        if ((f->attr & SBB_DM_ATTR_LEARNED) != 0U) {
            /* A learned value must be readable from one block to be checked. */
            if (first_blk != last_blk) {
                return -1;
            }
            /* Never overwrite a value the gauge has learned. A QMAX field counts as learned
             * only once Update Status bit 0 is set. */
            const int32_t cur = sbb_dm_get(blk, f->offset, f->len, false);
            const bool reseed = ((f->attr & SBB_DM_ATTR_QMAX) != 0U) && qmax_unlearned;
            if ((!fresh_por) && (cur != 0) && (!reseed)) {
                continue;
            }
        }
        if (f->len == 1U) {
            enc[0] = (uint8_t)((uint32_t)f->value & 0xFFU);
        } else {
            enc[0] = (uint8_t)(((uint32_t)f->value >> 8) & 0xFFU);  /* big-endian */
            enc[1] = (uint8_t)((uint32_t)f->value & 0xFFU);
        }
        /* Byte-granular: a field at offset 31 (e.g. State/Sleep Current) puts its MSB in
         * block 0 (0x5F) and its LSB in block 1 (0x40) - "0x40 + offset modulo 32"
         * [SLUUAS7B §6.1.1 p.29]. Only the bytes of this block are patched. */
        for (uint32_t b = 0U; b < f->len; b++) {
            const uint32_t abs_off = (uint32_t)f->offset + b;
            if ((abs_off / SBB_DM_BLOCK_SIZE) != block) {
                continue;
            }
            const uint32_t idx = abs_off % SBB_DM_BLOCK_SIZE;
            if (blk[idx] != enc[b]) {
                blk[idx] = enc[b];
                changed++;
            }
        }
    }
    if (n_fields_out != NULL) {
        *n_fields_out = n_in_block;
    }
    return changed;
}
