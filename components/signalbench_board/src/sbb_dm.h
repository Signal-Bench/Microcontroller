/*
 * sbb_dm.h - BQ27411-G1 data-memory block logic (pure, no I/O, host-testable).
 *
 * Data memory is accessed in 32-byte blocks: DataClass(0x3E)=subclass,
 * DataBlock(0x3F)=offset/32, BlockData(0x40..0x5F), BlockDataChecksum(0x60).
 * Multi-byte DM values are BIG-endian (SLUUAS7B §3.1 p.15: Design Capacity 1200 mAh is
 * written as 0x4A=0x04, 0x4B=0xB0). Checksum = 255 - (8-bit sum of the 32 block bytes)
 * (SLUUAS7B §3.1 step 10 p.15 and §5.6 p.27).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SBB_DM_BLOCK_SIZE 32U

/* Field attributes */
#define SBB_DM_ATTR_NONE    0U
/* Value is learned/maintained by the gauge: only written on a fresh gauge POR
 * (Flags[ITPOR]=1 at boot) or while it still holds the as-shipped zero default,
 * so a forced reconfiguration never wipes learned data. */
#define SBB_DM_ATTR_LEARNED 1U
/* Qmax only (with LEARNED): also (re)seeded while State/Update Status bit 0 = 0, i.e. the
 * gauge has not learned a Qmax yet (SLUUAS7B §6.5.2.3.2 p.45), so a corrected seed reaches a
 * gauge that is still running on the old one. Once bit 0 is set the learned Qmax is kept. */
#define SBB_DM_ATTR_QMAX    2U

typedef struct {
    uint8_t subclass;  /* Subclass ID (decimal in TRM) */
    uint8_t offset;    /* byte offset within the subclass */
    uint8_t len;       /* 1 or 2 bytes */
    uint8_t attr;      /* SBB_DM_ATTR_* */
    int32_t value;     /* signed or unsigned, encoded big-endian into len bytes */
} sbb_dm_field_t;

typedef struct {
    uint8_t subclass;
    uint8_t block;     /* offset / 32 */
} sbb_dm_block_id_t;

/* 255 - (sum of the 32 bytes mod 256) */
uint8_t sbb_dm_checksum(const uint8_t blk[SBB_DM_BLOCK_SIZE]);

/*
 * Patch every field of `fields` that lives in (subclass, block) into blk.
 * fresh_por: gauge RAM was just reset to defaults (ITPOR=1) -> LEARNED fields are written.
 * qmax_unlearned: Update Status bit 0 = 0 -> LEARNED|QMAX fields are written too.
 * Returns the number of bytes that changed; *n_fields_out = fields that belong to this block.
 * Fields that straddle a block boundary are patched byte-by-byte (each block gets its bytes).
 * Returns -1 on a malformed field (len not 1/2, or a LEARNED field straddling blocks).
 */
int sbb_dm_patch_block(uint8_t blk[SBB_DM_BLOCK_SIZE], uint8_t subclass, uint8_t block,
                       const sbb_dm_field_t *fields, size_t n_fields, bool fresh_por,
                       bool qmax_unlearned, size_t *n_fields_out);

/* Read a field's current big-endian value from a block (0 if not in block). */
int32_t sbb_dm_get(const uint8_t blk[SBB_DM_BLOCK_SIZE], uint8_t offset_in_subclass, uint8_t len,
                   bool is_signed);
