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
    uint8_t *v;

    if (out == NULL || r == NULL || out_max < frame_len) {
        return 0u;
    }
    if (!sb_wire_write_header(out, frame_len, SB_TRANSPORT_SYSTEM, 0u, seq)) {
        return 0u;
    }
    out[0] = r->soc_pct <= 100u ? r->soc_pct : SB_WIRE_BATTERY_UNKNOWN;
    if (out[0] == SB_WIRE_BATTERY_UNKNOWN || r->gauge_flags == SBB_REPORT_NA_U16 ||
        r->state == SBB_BATT_STATE_GAUGE_INVALID) {
        out[2] |= SB_MCU_ERROR_GAUGE;
    }
    if (link != NULL) {
        // link_errors aggregates FPGA and MCU failures. The BLE boundary adds
        // their separately classified error indicators from the live snapshot.
        if (link->fpga_records_dropped != SB_LINK_STATS_NA && link->fpga_records_dropped != 0u) {
            out[1] |= SB_FPGA_ERROR_DROPPED;
        }
        if (link->ble_failures_or_drops != SB_LINK_STATS_NA && link->ble_failures_or_drops != 0u) {
            out[2] |= SB_MCU_ERROR_BLE;
        }
    }
    out[SB_WIRE_HEADER_LEN] = SB_TLV_BATTERY_STATUS;
    out[SB_WIRE_HEADER_LEN + 1u] = SB_BATTERY_STATUS_LEN;

    v = &out[SB_WIRE_HEADER_LEN + 2u];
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
