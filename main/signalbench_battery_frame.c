#include "signalbench_battery_frame.h"

static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    put_le16(p, (uint16_t)(v & 0xFFFFu));
    put_le16(&p[2], (uint16_t)(v >> 16));
}

size_t sb_battery_encode_frame(uint8_t *out, size_t out_max, uint16_t seq,
                               const sbb_battery_report_t *r)
{
    return sb_battery_encode_frame_ex(out, out_max, seq, r, NULL);
}

size_t sb_battery_encode_frame_ex(uint8_t *out, size_t out_max, uint16_t seq,
                                  const sbb_battery_report_t *r, const sb_link_stats_t *link)
{
    const size_t frame_len = (link != NULL) ? SB_BATTERY_LINK_FRAME_LEN : SB_BATTERY_FRAME_LEN;
    const uint16_t tlv_len = (uint16_t)(frame_len - 8u);
    uint8_t *v;

    if (out == NULL || r == NULL || out_max < frame_len) {
        return 0u;
    }
    out[0] = 0x53u;            // 'S'
    out[1] = 0x42u;            // 'B'
    out[2] = 0x01u;            // version
    out[3] = 0x00u;            // flags
    put_le16(&out[4], seq);
    put_le16(&out[6], tlv_len);
    out[8] = 0x01u;            // Transport Type
    out[9] = 1u;
    out[10] = SB_TRANSPORT_SYSTEM;
    out[11] = SB_TLV_BATTERY_STATUS;
    out[12] = SB_BATTERY_STATUS_LEN;

    v = &out[13];
    put_le32(&v[0], r->uptime_ms);
    put_le16(&v[4], r->vbat_mv);
    put_le16(&v[6], (uint16_t)r->current_ma);   // two's complement, LE
    v[8] = r->soc_pct;
    put_le16(&v[9], r->rm_mah);
    put_le16(&v[11], r->fcc_mah);
    put_le16(&v[13], r->gauge_flags);
    v[15] = r->state;

    if (link != NULL) {
        uint8_t *t = &out[SB_BATTERY_FRAME_LEN];
        t[0] = SB_TLV_LINK_STATS;
        t[1] = SB_LINK_STATS_LEN;
        put_le32(&t[2], link->spi_transactions);
        put_le32(&t[6], link->link_frames_ok);
        put_le32(&t[10], link->link_errors);
        put_le32(&t[14], link->fpga_records_dropped);
        put_le32(&t[18], link->ble_frames_sent);
        put_le32(&t[22], link->ble_failures_or_drops);
    }
    return frame_len;
}
