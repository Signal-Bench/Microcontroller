/*
 * mcu-adversary: thin adapter between the black-box tests and the builder's
 * firmware API. Tests only call these; adv_glue.c maps them to the builder's
 * functions (names taken from notes/v5team/mcu-builder.md).
 */
#ifndef ADV_MCU_H
#define ADV_MCU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "adv_model.h"

/* ---- link engine (MCU side of link v2) ---- */
void ad_link_init(void);
/* MCU builds its next control block into mosi[read_len] (rest zero). */
void ad_link_ctrl(uint8_t *mosi, size_t read_len);
/* MCU processes one MISO frame. Returns true if accepted. New record bytes it
 * delivers (after skip/resync rules) are appended to data[*data_len]. */
bool ad_link_rx(const uint8_t *miso, size_t read_len, uint8_t *data, size_t *data_len);
/* Queue a register op to be carried by the next control block(s). */
void ad_link_reg_write(uint8_t addr, uint32_t value);
void ad_link_reg_read(uint8_t addr);
/* 0 pending, 1 done OK (value set), -1 failed (BAD_ADDR / mismatch) */
int ad_link_reg_result(uint32_t *value);
/* app wants streaming on/off (STREAM_ENABLE / CTRL); completes like a reg op */
void ad_link_stream(bool on);
/* the merged FPGA-errors byte the MCU would put in the next BLE header */
uint8_t ad_link_ble_fpga_err(void);

/* ---- records -> BLE ---- */
#define AD_MAX_PKTS 64
typedef struct {
    uint8_t b[256];
    size_t n;
} ad_pkt_t;
/* Reset the record parser/encoder for protocol `proto` (UART baud for TLV 50). */
void ad_rec_init(uint8_t proto, uint32_t uart_baud);
/* Feed link payload bytes (record bytes in wire order). */
void ad_rec_feed(const uint8_t *bytes, size_t n);
/* Flush everything pending into BLE notifications; returns packet count. */
int ad_rec_flush(ad_pkt_t *pkts, int max);
/* parser resync / error count observed by the MCU (MCU-errors bit 02 source) */
uint32_t ad_rec_resyncs(void);

/* ---- command channel with the FPGA model behind the link ---- */
void ad_cmd_init(adv_fpga_t *fpga);
/* Execute one command write; returns reply length (0 = no reply). */
size_t ad_cmd(const uint8_t *cmd, size_t n, uint8_t *reply, size_t reply_max);
/* run the link for `transfers` reads (reconciliation, streaming) */
void ad_cmd_run_link(int transfers);

/* ---- end-to-end (firmware glue only) ---- */
/* link context: deliver BLE packets instead of record bytes */
void ad_link_ble(bool on);
int ad_link_packets(ad_pkt_t *pkts, int max);
/* command context: BLE packets produced while commands / run_link moved data */
int ad_cmd_packets(ad_pkt_t *pkts, int max);
/* current status snapshot bytes */
void ad_status(uint8_t *fpga_err, uint8_t *mcu_err);

#endif
