/*
 * mcu-adversary: independent spec model for SignalBench V5.
 * Written from notes/V5_FPGA_SPEC.md (§4, §5, §6, §7, §7b, §8, §9),
 * notes/V5_MCU_APP_SPEC.md (M2-M9) and the MCU docs
 * STATUS_TLV_PACKET_FORMAT.md / BLE_CONTROL_PROTOCOL.md.
 * Shares NO code with the builder's firmware.
 */
#ifndef ADV_MODEL_H
#define ADV_MODEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---------- tiny test harness ---------- */
extern int adv_pass, adv_fail;
#define ADV_CHECK(cond, ...)                                                 \
    do {                                                                     \
        if (cond) {                                                          \
            adv_pass++;                                                      \
        } else {                                                             \
            adv_fail++;                                                      \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);                      \
            printf(__VA_ARGS__);                                             \
            printf("\n");                                                    \
        }                                                                    \
    } while (0)
int adv_summary(const char *name);
void adv_hex(const char *label, const uint8_t *b, size_t n);
bool adv_mem_eq(const char *what, const uint8_t *got, size_t got_n,
                const uint8_t *exp, size_t exp_n);

/* ---------- CRC-16/CCITT-FALSE ---------- */
uint16_t adv_crc16(const uint8_t *p, size_t n);

/* ---------- link v2 (FPGA §4) ---------- */
#define ADV_CTRL_MAGIC_V2 0x5D
#define ADV_CTRL_LEN 15
#define ADV_FLAG_ACK_VALID 0x01
#define ADV_FLAG_REG_WRITE 0x02
#define ADV_FLAG_REG_READ 0x04

#define ADV_FRAME_HDR 33  /* bytes before samples */
#define ADV_FRAME_OVH 35  /* header + CRC */
#define ADV_MAX_FRAME_SAMPLES 2036

/* link status byte 26 */
#define ADV_LS_ACK_APPLIED 0x01
#define ADV_LS_CTRL_BAD 0x02
#define ADV_LS_ACK_REJECTED 0x04
#define ADV_LS_DROPPED 0x08
#define ADV_LS_REG_OK 0x10
#define ADV_LS_REG_BAD_ADDR 0x20

typedef struct {
    uint8_t magic;
    uint32_t ack;
    uint16_t read_len;
    uint8_t flags;
    uint8_t addr;
    uint32_t value;
    bool crc_ok;
} adv_ctrl_t;

void adv_ctrl_encode(uint8_t out[ADV_CTRL_LEN], uint32_t ack, uint16_t read_len,
                     uint8_t flags, uint8_t addr, uint32_t value);
/* decode a MOSI buffer of length n; returns false if too short */
bool adv_ctrl_decode(const uint8_t *mosi, size_t n, adv_ctrl_t *c);

/* Build one MISO frame into out[read_len]. Returns bytes of the frame proper
 * (33 + 2*count + 2); rest is 0xFF fill. */
size_t adv_frame_build(uint8_t *out, size_t read_len, uint32_t start,
                       const uint16_t *samples, uint16_t count, uint32_t dropped,
                       uint8_t link_status, uint8_t cap_status, uint8_t reg_addr,
                       uint32_t reg_value);

/* ---------- registers (FPGA §5) ---------- */
enum {
    R_ID = 0x00, R_VERSION = 0x01, R_CTRL = 0x02, R_STATUS = 0x03,
    R_PROTO_SEL = 0x04, R_ERR_CNT = 0x05, R_REC_BYTES = 0x06,
    R_UART_BAUD = 0x10, R_UART_FORMAT = 0x11, R_UART_SRC = 0x14,
    R_CAN_BRP = 0x20, R_SPI_MODE = 0x30, R_SPI_RATE = 0x34,
    R_I2C_RATE = 0x40, R_TRIG = 0x50, R_TRIG_LEN = 0x51,
};
enum { CTRL_STREAM = 1, CTRL_ARM = 2, CTRL_STOP = 3, CTRL_DOWNLOAD = 4 };
enum { ST_IDLE = 0, ST_STREAMING, ST_ARMED, ST_RECORDING, ST_DONE, ST_DOWNLOADING };
#define STATUS_RESTARTED 0x08
#define STATUS_RATE_ERR 0x10
#define STATUS_FRAME_ERR 0x20
#define STATUS_DROPPED 0x40
#define STATUS_BUS_STUCK 0x80
enum { P_I2C = 0, P_SPI = 1, P_DIO = 2, P_CAN = 3, P_UART = 4, P_NONE = 0xFF };

/* ---------- FPGA-side link model ---------- */
#define ADV_RING_SAMPLES 65536
typedef struct {
    /* ring: samples at stream offsets [rd, wr) */
    uint16_t ring[ADV_RING_SAMPLES];
    uint8_t is_start[ADV_RING_SAMPLES]; /* sample begins a record */
    uint32_t rd, wr, sent_hi; /* sent_hi = highest offset ever sent (exclusive) */
    uint32_t dropped_records;
    bool dropped_since_frame;
    uint32_t regs[256];
    bool reg_exists[256];
    bool reg_writable[256];
    uint8_t state;
    bool restarted;
    uint8_t err_flags; /* RATE_ERR/FRAME_ERR/DROPPED/BUS_STUCK bits of STATUS */
    int restart_count;
    int writes_applied;
    /* fault injection, consumed per transfer */
    int corrupt_next_frames;     /* flip a bit in the frame CRC */
    int corrupt_next_sync;       /* break A5 */
    int truncate_next_frames;    /* claim count larger than fits */
    int corrupt_next_payload;
    int ctrl_bad_next;           /* next control block arrives corrupt (CTRL_BAD) */    /* flip a bit in the first sample (CRC left stale) */
    bool force_bad_addr;         /* answer every register op with REG_BAD_ADDR */
    bool dead;                   /* FPGA not responding: MISO all 0xFF */
    int mangle_addr;
    /* bytes of records flushed (never acked) by restarts, for the fuzz test */
    uint8_t *flushed;
    size_t nflushed, flushed_cap;             /* >0: writes to this address store value ^ 1 (read-back mismatch) */
    /* statistics */
    int transfers;
    int ctrl_bad;
    int ack_rejected;
} adv_fpga_t;

void adv_fpga_init(adv_fpga_t *f);
/* FPGA reboot keeping the fuzz bookkeeping (flushed list): unacked ring data is lost */
void adv_fpga_reboot(adv_fpga_t *f);
/* push a whole record (even length) into the ring; returns false if dropped */
bool adv_fpga_push_record(adv_fpga_t *f, const uint8_t *rec, size_t len);
/* record mode: append a record to the recording (state must be RECORDING) */
void adv_fpga_record(adv_fpga_t *f, const uint8_t *rec, size_t len);
/* recording buffer */
extern uint8_t adv_rec_buf[1 << 17];
extern size_t adv_rec_len;
/* one SPI transfer: mosi[n] in, miso[n] out */
void adv_fpga_transfer(adv_fpga_t *f, const uint8_t *mosi, uint8_t *miso, size_t n);
uint8_t adv_fpga_status_low(const adv_fpga_t *f);

/* ---------- records (FPGA §7, §7b, §8) ---------- */
#define CAN_REC_LEN 20
#define UART_REC_LEN 8
#define DIO_REC_LEN 8
#define I2C_REC_LEN 20
#define SPI_REC_LEN 24

typedef struct {
    bool ide, rtr, overload, ack_ok, crc_ok;
    uint8_t err;      /* 0..7 */
    uint32_t id;      /* 29 bits */
    bool dropped;
    uint8_t dlc;      /* 0..15 */
    uint8_t data[8];
    uint32_t ts;
} adv_can_t;
void adv_can_rec(uint8_t out[CAN_REC_LEN], const adv_can_t *c);

typedef struct {
    bool tx, framing, brk, dropped, parity_err, bit8;
    uint8_t data;
    uint32_t ts;
} adv_uart_t;
void adv_uart_rec(uint8_t out[UART_REC_LEN], const adv_uart_t *u);

typedef struct {
    uint8_t levels, edges;
    uint32_t ts;
} adv_dio_t;
void adv_dio_rec(uint8_t out[DIO_REC_LEN], const adv_dio_t *d);

typedef struct {
    bool rw, rstart, stop, timeout, dropped, cont;
    uint8_t addr, len;
    uint8_t data[8];
    uint16_t ack; /* BLE order: bit 8 address ACK, bit k = data byte k. Record stores FPGA order. */
    uint32_t ts;
} adv_i2c_t;
void adv_i2c_rec(uint8_t out[I2C_REC_LEN], const adv_i2c_t *r);

typedef struct {
    bool cs_end, cont, dropped;
    uint8_t count;
    uint8_t mosi[8], miso[8];
    uint32_t ts;
} adv_spi_t;
void adv_spi_rec(uint8_t out[SPI_REC_LEN], const adv_spi_t *r);

/* ---------- expected BLE TLV groups (from the spec) ---------- */
/* each returns bytes written */
size_t adv_tlv_can(uint8_t *out, const adv_can_t *c, bool link_dropped);
size_t adv_tlv_dio(uint8_t *out, const adv_dio_t *d);

/* ---------- BLE packet decode ---------- */
#define ADV_BLE_HDR 5
#define ADV_BLE_MAX_PAYLOAD 239
typedef struct {
    uint8_t battery, fpga_err, mcu_err, proto, len;
    const uint8_t *payload;
} adv_ble_t;
/* returns false (with reason) if the header is malformed */
bool adv_ble_parse(const uint8_t *p, size_t n, adv_ble_t *out, const char **why);

typedef struct {
    uint8_t tag, len;
    const uint8_t *val;
} adv_tlv_t;
/* split payload into TLVs; returns count, or -1 if a TLV runs past the end */
int adv_tlv_split(const uint8_t *p, size_t n, adv_tlv_t *out, int max);

static inline uint32_t adv_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint16_t adv_le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline void adv_put_le32(uint8_t *p, uint32_t v) {
    p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}
static inline void adv_put_be32(uint8_t *p, uint32_t v) {
    p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v;
}
static inline uint32_t adv_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

#endif
