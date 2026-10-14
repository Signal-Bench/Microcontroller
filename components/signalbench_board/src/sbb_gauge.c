/*
 * sbb_gauge.c - BQ27411-G1 (U3) fuel gauge @ 0x55 on I2C0.
 *
 * Sources (local cached PDFs, ~/.claude/registry/datasheets/pdf/):
 *   [TRM] SLUUAS7B "bq27411-G1 Technical Reference" (BQ27411-G1_TI_programming-manual.pdf)
 *   [DS]  SLUSBN7D "bq27411-G1" data sheet          (BQ27411-G1_TI_datasheet.pdf)
 *   [TRM41] SLUUAC9A bq27441-G1 TRM (sibling part, used ONLY to resolve one SLUUAS7B conflict)
 *
 * Bus rules enforced here:
 *   - >= 66 us bus-free time between ALL packets addressed to the gauge [DS 8.5.4.3 p.11]
 *     -> G_TBUF_US = 100 us, measured with esp_timer, busy-wait for the remainder.
 *   - host must not issue any standard command more than twice per second, else the
 *     gauge watchdog may reset it [DS 8.5.4.3 p.11]
 *     -> every packet addressed to a word command (0x00..0x3D) is spaced >= 500 ms from
 *        the previous one (conservative: each packet counts, incl. both halves of a
 *        Control() subcommand). Steady-state polling uses ONE incremental read per period.
 *   - clock stretch up to 4 ms [DS 8.5.4.4 p.12] -> 10 ms SCL timeout (sbb_i2c.c).
 *   - 100 kHz -> incremental (multi-byte) writes allowed [DS 8.5.4.3 p.11].
 *
 * NEVER sent by this driver: SHUTDOWN_ENABLE 0x001B, SHUTDOWN 0x001C (RAM config lost and
 * the wake-up pin is the PROG/GPOUT pad), RESET 0x0041, SET_HIBERNATE 0x0011, SEALED 0x0020.
 *
 * Configuration policy (gauge RAM is almost all ZERO after a gauge POR because the OTP is
 * unprogrammed [TRM §6.3 p.30, Tables 6-2..6-5 "Default" column pp.31-34]):
 *   reconfigure if Flags[ITPOR]=1, or DesignCapacity() != CONFIG value (completion marker:
 *   subclass 82 block 0 is written LAST, so a config interrupted by power-off - after which
 *   the gauge's 240 s CFGUPDATE timeout clears ITPOR [TRM §2.4.3 p.9] - is detected and
 *   redone), or CONFIG_SBB_GAUGE_FORCE_RECONFIG; all of these exit with SOFT_RESET.
 *   Otherwise every block is read back and diffed against the table ("drift": the firmware's
 *   values changed since the gauge was configured). Drift is rewritten in place and exits with
 *   EXIT_RESIM: no new OCV measurement, so a mid-run settings change neither takes an OCV
 *   under load nor touches learned values [TRM Table 4-2 p.18].
 */
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "sbb_internal.h"
#include "sbb_dm.h"

static const char *TAG = "SBB";

/* ---- I2C address: 7-bit 1010101 = 0x55 [DS 8.5.4.1 p.10] ---- */
#define G_ADDR                 0x55U

/* ---- Standard commands, little-endian words [TRM Table 4-1 p.17] ---- */
#define G_CMD_CONTROL          0x00U
#define G_CMD_TEMPERATURE      0x02U
#define G_CMD_FLAGS            0x06U
#define G_CMD_STATE_OF_HEALTH  0x20U
/* ---- Extended commands [TRM Table 5-1 p.26] ---- */
#define G_EXT_DESIGN_CAPACITY  0x3CU
#define G_EXT_DATA_CLASS       0x3EU
#define G_EXT_DATA_BLOCK       0x3FU
#define G_EXT_BLOCK_DATA       0x40U
#define G_EXT_BLOCK_CHECKSUM   0x60U
#define G_EXT_BLOCK_CONTROL    0x61U
#define G_RATE_LIMITED_LAST    0x3DU /* word commands 0x00..0x3D are paced at 2/s */

/* ---- Control() subcommands [TRM Table 4-2 p.18] ---- */
#define G_SUB_CONTROL_STATUS   0x0000U
#define G_SUB_DEVICE_TYPE      0x0001U
#define G_SUB_DM_CODE          0x0004U
#define G_SUB_CHEM_ID          0x0008U
#define G_SUB_BAT_INSERT       0x000CU
#define G_SUB_SET_CFGUPDATE    0x0013U
#define G_SUB_SOFT_RESET       0x0042U
#define G_SUB_EXIT_RESIM       0x0044U  /* exit CFGUPDATE, no OCV, resimulate [TRM Table 4-2 p.18] */

/* ---- Expected identity ---- */
#define G_DEVICE_TYPE_EXPECTED 0x0421U  /* [TRM §4.1.2 p.19] */
#define G_CHEM_ID_EXPECTED     0x0128U  /* -G1A [TRM §4.1.6 p.20] */
#define G_DM_CODE_EXPECTED     0x80U    /* -G1A [TRM Table 6-2 p.31 / §6.5.1.5.3 p.39] */

/* CONTROL_STATUS high byte bit5 = SS (sealed) [TRM Table 4-3 p.19] */
#define G_CTRL_STATUS_SS       (1U << 13)
/* R_a RAM (89): Cell0 R_a 0..14, I2, offsets 0..28, unit 2^-10 ohm [TRM Table 6-4 p.34] */

/* ---- Timing ---- */
#define G_TBUF_US              100      /* >= 66 us [DS 8.5.4.3 p.11] + margin */
#define G_STD_MIN_GAP_MS       600U     /* <= 2 standard commands / s [DS 8.5.4.3 p.11]; 600 not 500 because
                                          * sbb_now_ms() truncates (a "500 ms" gap can be 499.x ms) - review F3 */
/* CFGUPMODE set/clear "may take up to 1 second" [TRM §3.1 steps 3/13 p.15]; 3x margin */
#define G_CFGMODE_TIMEOUT_MS   3000U
/* Settle after DataClass/DataBlock select and after checksum commit. Not specified by TI;
 * [ASSUMPTION] engineering margin, >= 1 RTOS tick. */
#define G_DM_SETTLE_MS         10U
#define G_RETRIES              3U
#define G_CFG_ATTEMPTS         2U

/* =====================================================================================
 * Data-memory values written on (re)configuration.
 * Every value = TI "Typical" from [TRM] unless marked CELL (Charles's PKCELL LP503562
 * 1200 mAh cell, via Kconfig) or CHOSEN (App-Dep field; reasoning given).
 * Offsets/types from the summary tables [TRM Tables 6-2/6-3/6-5 pp.31-34], cross-checked
 * against the parameter descriptions [TRM §6.5 pp.35-52]. DM is big-endian.
 * Fields NOT written (kept by read-modify-write): DM Code, Update Status (gauge-owned,
 * bit 0 "should never be modified" §6.5.2.3.2 p.45), Q Invalid Max/Min V, Default Design
 * Cap, Taper Voltage, V at Chg Term (factory-preprogrammed for the CHEM_ID, Table 6-3
 * p.33), R_a NVM/RAM (Table 6-4 p.34: Typical "App Dep"/"Dynamic" - no TI value exists),
 * CC Cal / Board Offset / Codes (factory calibration, Table 6-5 p.34).
 * ===================================================================================== */
#define SC_SAFETY      2U
#define SC_CHG_TERM    36U
#define SC_DATA        48U
#define SC_DISCHARGE   49U
#define SC_REGISTERS   64U
#define SC_POWER       68U
#define SC_IT_CFG      80U
#define SC_CURR_THRESH 81U
#define SC_STATE       82U
#define SC_CURRENT     107U
#define SC_RA_RAM      89U

/* Qmax Cell 0 is normalised: 16384 = 100 % of Design Capacity (see the State block note). */
#define G_QMAX_SEED_RAW (((CONFIG_SBB_GAUGE_QMAX_SEED_MAH * 16384) + (CONFIG_SBB_GAUGE_DESIGN_CAPACITY_MAH / 2)) \
                         / CONFIG_SBB_GAUGE_DESIGN_CAPACITY_MAH)

/* R_a seed, 15 grid points (point 0 = full, 14 = empty), mOhm at 25 C. Source: bq27441-G1 TRM
 * SLUUAC9A §6.4.3.1 p.48, -G1A defaults (the same CHEM_ID 0x0128 profile: the -G1A ROM fills R_a
 * RAM from these on reset). SLUUAS7B Table 6-4 p.34 gives the bq27411 R_a NVM/RAM with NO
 * default (App Dep, OTP 0), so on this unprogrammed part R_a RAM starts all zero - read back as
 * LEARN_RA 0,...,0 on 2026-10-13 - and Ra can never learn up from zero: New Ra =
 * min(Ra_new, Ra_old x Max Res Factor / 10) [SLUUAS7B §6.5.2.1 p.40]. Scaled by
 * CONFIG_SBB_GAUGE_RA_SEED_PCT (100 = TI as-is).
 * Only R_a RAM (89) is written: R_a NVM (88) does not take a RAM-mode write ("DM 88/0 verify
 * failed", board 2, 2026-10-13), and a reset reloads RAM from it - hence the post-SOFT_RESET
 * drift pass in sbb_gauge_boot(). LEARNED: only written while zero (or on a fresh POR). */
#define G_RA(v) ((((int32_t)(v) * CONFIG_SBB_GAUGE_RA_SEED_PCT) + 50) / 100)
#define G_RA_SEED_LIST(X) \
    X(0, 102) X(1, 102) X(2, 99) X(3, 107) X(4, 72) X(5, 59) X(6, 62) X(7, 63) \
    X(8, 53) X(9, 47) X(10, 60) X(11, 70) X(12, 140) X(13, 369) X(14, 588)
#define G_RA_RAM_FIELD(i, v) { SC_RA_RAM, (uint8_t)(2 * (i)), 2, SBB_DM_ATTR_LEARNED, G_RA(v) },

#define F(sc, off, len, val)  { (uint8_t)(sc), (uint8_t)(off), (uint8_t)(len), SBB_DM_ATTR_NONE, (int32_t)(val) }
#define FL(sc, off, len, val) { (uint8_t)(sc), (uint8_t)(off), (uint8_t)(len), SBB_DM_ATTR_LEARNED, (int32_t)(val) }

static const sbb_dm_field_t s_dm_fields[] = {
    /* --- Safety (2): Table 6-2 p.31, §6.5.1.1.1 p.35 --- */
    F(SC_SAFETY,       0, 2,   550),  /* Over Temp, 0.1 degC (55.0 C) - gauge DIE temp only */
    F(SC_SAFETY,       2, 2,     0),  /* Under Temp, 0.1 degC (0.0 C) */
    F(SC_SAFETY,       4, 1,    50),  /* Temp Hys, 0.1 degC */
    /* --- Charge Termination (36): Table 6-2 p.31, §6.5.1.2 pp.35-36 --- */
    F(SC_CHG_TERM,     0, 2,    25),  /* Min Taper Capacity, mAh */
    F(SC_CHG_TERM,     2, 1,    40),  /* Current Taper Window, s */
    F(SC_CHG_TERM,     3, 1,    99),  /* TCA Set %, I1 */
    F(SC_CHG_TERM,     4, 1,    95),  /* TCA Clear %, I1 */
    F(SC_CHG_TERM,     5, 1,    -1),  /* FC Set %, I1 (-1 = set FC on primary charge termination) */
    F(SC_CHG_TERM,     6, 1,    98),  /* FC Clear %, I1 */
    F(SC_CHG_TERM,     7, 2,    50),  /* DODatEOC Delta T, 0.1 degC */
    /* --- Data (48): Table 6-2 p.31, §6.5.1.3 p.36 --- */
    F(SC_DATA,         2, 1,    -3),  /* Initial Standby, mA, I1 */
    F(SC_DATA,         3, 2,  -200),  /* Initial MaxLoad, mA, I2 */
    /* --- Discharge (49): Table 6-2 p.31, §6.5.1.4 p.37 --- */
    F(SC_DISCHARGE,    0, 1,    10),  /* SOC1 Set Threshold, % */
    F(SC_DISCHARGE,    1, 1,    15),  /* SOC1 Clear Threshold, % */
    F(SC_DISCHARGE,    2, 1,     2),  /* SOCF Set Threshold, % */
    F(SC_DISCHARGE,    3, 1,     5),  /* SOCF Clear Threshold, % */
    /* --- Registers (64): Table 6-2 p.31, Tables 6-6/6-7 p.38 --- */
    F(SC_REGISTERS,    0, 2, 0x25F8), /* OpConfig: RSVD1 bits set, SLEEP=1, RMFCC=1, TEMPS=0 (internal sensor) */
    F(SC_REGISTERS,    2, 1,  0x0F),  /* OpConfigB: RSVD1 bits set, SMOOTHEN=1 */
    /* --- Power (68): Table 6-2 p.31, §6.5.1.6 p.39 --- */
    F(SC_POWER,        7, 2,     3),  /* Hibernate I, mA (only used if host sets [HIBERNATE]; we never do) */
    /* Hibernate V: App Dep. CHOSEN 2450 mV = the Table 6-2 minimum (also >= the 2400 min of
     * §6.5.1.6.2). The gauge enters HIBERNATE when Voltage() < Hibernate V (§6.5.1.6.2 p.39,
     * §2.4.6 p.10); 2450 mV is far below Terminate Voltage (3000 mV) and the cell's normal
     * range, so hibernate is never entered in normal use. The OTP default 0 is outside the
     * documented 2400/2450..3000 range, which the gauge does not bound-check (§6.1.1 p.29). */
    F(SC_POWER,        9, 2,  2450),
    F(SC_POWER,       11, 1,     1),  /* FS Wait, s */
    /* --- IT Cfg (80): Table 6-3 p.32, §6.5.2.1 pp.40-43 (3 blocks: 0-31, 32-63, 64-95) --- */
    F(SC_IT_CFG,       4, 2,    30),  /* Sec. Relax Time, s */
    F(SC_IT_CFG,      10, 1,     8),  /* Average Time, counts */
    F(SC_IT_CFG,      17, 1,    70),  /* Min DOD Res Update, % */
    F(SC_IT_CFG,      19, 1,    20),  /* Max Res Factor */
    F(SC_IT_CFG,      20, 1,     5),  /* Min Res Factor */
    F(SC_IT_CFG,      22, 2,   800),  /* Ra Filter */
    F(SC_IT_CFG,      28, 1,    10),  /* Max V Delta */
    F(SC_IT_CFG,      35, 1,    92),  /* Fast Qmax Start DOD %, block 1 */
    F(SC_IT_CFG,      36, 1,    96),  /* Fast Qmax End DOD % */
    F(SC_IT_CFG,      37, 2,   125),  /* Fast Qmax Start Volt Delta, mV */
    F(SC_IT_CFG,      39, 2,     4),  /* Fast Qmax Current Threshold, 0.1 Hr rate */
    F(SC_IT_CFG,      41, 1,     3),  /* Fast Qmax Min Points */
    F(SC_IT_CFG,      42, 1,    25),  /* Fast Qmax Volt Buffer, mV */
    F(SC_IT_CFG,      44, 1,    15),  /* Qmax Capacity Err, 0.1 % */
    F(SC_IT_CFG,      45, 1,    20),  /* Max Qmax Change, % */
    F(SC_IT_CFG,      48, 2,   500),  /* ResRelax Time, s */
    F(SC_IT_CFG,      52, 2,     0),  /* User Rate-mW, cW (Typical 0; unused with Load Select=1) */
    F(SC_IT_CFG,      54, 2,     0),  /* Reserve Cap-mWh, 10 mW (Typical 0) */
    F(SC_IT_CFG,      59, 1,     1),  /* Max Sim Rate, Hr rate */
    F(SC_IT_CFG,      60, 1,    20),  /* Min Sim Rate, Hr rate */
    F(SC_IT_CFG,      61, 2,    11),  /* Ra Max Delta, mOhm */
    F(SC_IT_CFG,      70, 2,     0),  /* Min Delta Voltage, block 2 */
    F(SC_IT_CFG,      72, 2,   200),  /* Max Delta Voltage */
    F(SC_IT_CFG,      74, 2,   100),  /* DeltaV Max dV, mV */
    F(SC_IT_CFG,      76, 1,     2),  /* TermV Valid t, s */
    /* --- Current Thresholds (81): Table 6-3 p.33, §6.5.2.2 pp.43-45 --- */
    /* Current thresholds: CHOSEN, not TI Typical (167/100/250 = C/16.7, C/10, C/25 = 72/120/48 mA
     * at 1200 mAh). Measured 2026-10-12/13: the board draws 39-42 mA in RUN on battery, below
     * both the Typical discharge threshold and the Typical Quit Current, so the gauge never saw a
     * discharge (Flags[DSG]=0 for 23 h), sat in RELAX taking OCVs under load, and learned nothing;
     * and with Quit (48 mA) above the taper current (46 mA) the charge taper fell into RELAX before
     * primary charge termination could qualify (Flags[FC] never set). Rules [TRM §6.5.2.2 pp.43-44]:
     * Quit < Dsg and Chg thresholds, Quit above standby; here also taper > Quit. Values via Kconfig
     * so they can follow the idle-RUN measurement. */
    F(SC_CURR_THRESH,  0, 2, CONFIG_SBB_GAUGE_DSG_THRESHOLD),  /* Dsg Current Threshold, 0.1 h rate */
    F(SC_CURR_THRESH,  2, 2, CONFIG_SBB_GAUGE_CHG_THRESHOLD),  /* Chg Current Threshold, 0.1 h rate */
    F(SC_CURR_THRESH,  4, 2, CONFIG_SBB_GAUGE_QUIT_CURRENT),   /* Quit Current, 0.1 h rate */
    F(SC_CURR_THRESH,  6, 2,    60),  /* Dsg Relax Time, s */
    F(SC_CURR_THRESH,  8, 1,    60),  /* Chg Relax Time, s */
    F(SC_CURR_THRESH,  9, 1,     1),  /* Quit Relax Time, s */
    F(SC_CURR_THRESH, 10, 1,   179),  /* Transient Factor Charge */
    F(SC_CURR_THRESH, 11, 1,   179),  /* Transient Factor Discharge */
    F(SC_CURR_THRESH, 12, 2,   400),  /* Max IR Correct, mV */
#if CONFIG_SBB_GAUGE_WRITE_DEADBAND
    /* --- Calibration / Current (107): Table 6-5 p.34, §6.5.4.3.1 p.52 --- */
    F(SC_CURRENT,      1, 1,     5),  /* Deadband, mA (OTP default 0) */
#endif
    /* --- State (82): Table 6-3 p.33, §6.5.2.3 pp.45-49 --- */
    /* Qmax Cell 0: Table 6-3 p.33 Typical = 16384; §6.5.2.3.1 p.45 says 400 mAh (TRM
     * internal conflict). 16384 = 2^14 is the normalised 100%-of-Design-Capacity value per
     * the sibling bq27441 TRM [TRM41 §6.4.2.3.1 p.42: Qmax(mAh) = QmaxCell0 x DesignCap / 2^14].
     * Confirmed on hardware 2026-10-12: with 16384 the gauge reported FCC 1194 for DesignCap 1200.
     * CELL seed CONFIG_SBB_GAUGE_QMAX_SEED_MAH (measured ~920 mAh usable 2026-10-12/13) instead of
     * 100 %. LEARNED: written only on a fresh POR or while zero, so a learned Qmax is never
     * overwritten. Update Status bit 0 is NOT a usable "learned" test: it can stay 0 after a
     * Qmax update (TI E2E), and reseeding on it reverted any learned Qmax to the seed at boot. */
    { SC_STATE, 0, 2, SBB_DM_ATTR_LEARNED, G_QMAX_SEED_RAW },
    /* Reserve Cap-mAh: Table 6-3 p.33 "App Dep"; §6.5.2.3.3 p.45 Typical 0 (== OTP default). */
    F(SC_STATE,        3, 2,     0),
    F(SC_STATE,        5, 1,  0x81),  /* Load Select/Mode: constant-power, present avg power (Table 6-8 p.46) */
    F(SC_STATE,       10, 2, CONFIG_SBB_GAUGE_DESIGN_CAPACITY_MAH),  /* CELL Design Capacity, mAh */
    F(SC_STATE,       12, 2, CONFIG_SBB_GAUGE_DESIGN_ENERGY_MWH),    /* CELL Design Energy, mWh */
    F(SC_STATE,       16, 2, CONFIG_SBB_GAUGE_TERMINATE_VOLTAGE_MV), /* CELL Terminate Voltage, mV (2800..3700) */
    F(SC_STATE,       26, 1,     1),  /* SOCI Delta, % */
    /* Taper Rate: TI Typical is 100 (Table 6-3 p.33) = C/10 = 120 mA. CHOSEN instead:
     * CONFIG_SBB_GAUGE_TAPER_RATE (default 260). Unit ".1 Hr rate" (Table 6-3 p.33,
     * §6.5.2.3.8 p.48); the same unit is defined for Fast Qmax Current Threshold as
     * "Current < C / threshold" (§6.5.2.1.7 p.41), so I_taper = DesignCap / (0.1 h x TaperRate)
     * = 1200 / 26 = 46.2 mA. Primary charge termination needs IRateAvg below this for two
     * Current Taper Windows AND Voltage() > Taper Voltage (§6.5.2.3.8 p.48). It must sit ABOVE
     * the BQ24232 termination current (ITERM max 41.5 mA with R7 = 2.49k, 28.3 mA with 3.65k,
     * per the orchestrator's netlist/datasheet check) or FC never sets; close to it so FC is
     * not declared early. Min Taper Capacity 25 mAh per 40 s window (= 2.25 A avg) stays
     * consistent (46 mA x 40 s = 0.5 mAh). [HARDWARE-VERIFY] Flags[FC] sets at /CHG release. */
    F(SC_STATE,       27, 2, CONFIG_SBB_GAUGE_TAPER_RATE),
    F(SC_STATE,       31, 2,    10),  /* Sleep Current, mA */
    FL(SC_STATE,      35, 2,   -50),  /* Avg I Last Run, mA (learned), block 1 */
    FL(SC_STATE,      37, 2,   -50),  /* Avg P Last Run, mW (learned) */
    FL(SC_STATE,      39, 2,     1),  /* Delta Voltage, mV (learned) */
    /* --- R_a RAM (89): Table 6-4 p.34, 15 x I2 at offsets 0..28 --- */
    G_RA_SEED_LIST(G_RA_RAM_FIELD)
};

/* Write order. State (82) block 0 holds Design Capacity, the completion marker -> LAST. */
static const sbb_dm_block_id_t s_dm_blocks[] = {
    { SC_SAFETY, 0 }, { SC_CHG_TERM, 0 }, { SC_DATA, 0 }, { SC_DISCHARGE, 0 },
    { SC_REGISTERS, 0 }, { SC_POWER, 0 },
    { SC_IT_CFG, 0 }, { SC_IT_CFG, 1 }, { SC_IT_CFG, 2 },
    { SC_CURR_THRESH, 0 },
#if CONFIG_SBB_GAUGE_WRITE_DEADBAND
    { SC_CURRENT, 0 },
#endif
    { SC_RA_RAM, 0 },
    { SC_STATE, 1 }, { SC_STATE, 0 },
};

_Static_assert(G_QMAX_SEED_RAW <= 32767, "Qmax seed exceeds the I2 range (seed > 2x design capacity)");
/* Relax entry must not pre-empt the charge taper, and Quit must sit below both mode thresholds
 * (all three in the same 0.1 h rate unit: a LARGER number is a SMALLER current). */
_Static_assert(CONFIG_SBB_GAUGE_QUIT_CURRENT > CONFIG_SBB_GAUGE_TAPER_RATE,
               "Quit Current >= taper current: the taper enters RELAX before FC can qualify");
_Static_assert((CONFIG_SBB_GAUGE_QUIT_CURRENT > CONFIG_SBB_GAUGE_DSG_THRESHOLD) &&
               (CONFIG_SBB_GAUGE_QUIT_CURRENT > CONFIG_SBB_GAUGE_CHG_THRESHOLD),
               "Quit Current must be below the Dsg and Chg thresholds [TRM 6.5.2.2.3 p.44]");
#if CONFIG_SBB_GAUGE_WRITE_DEADBAND
/* Quit Current (0.1 mA) must stay above the 5 mA current deadband. */
_Static_assert(((CONFIG_SBB_GAUGE_DESIGN_CAPACITY_MAH * 100) / CONFIG_SBB_GAUGE_QUIT_CURRENT) > 50,
               "Quit Current at or below the 5 mA deadband");
#endif

/* Taper current (0.1 mA) must exceed the worst-case BQ24232 ITERM of 41.5 mA. */
_Static_assert(((CONFIG_SBB_GAUGE_DESIGN_CAPACITY_MAH * 100) / CONFIG_SBB_GAUGE_TAPER_RATE) > 415,
               "gauge taper current <= 41.5 mA charger termination: FC would never set");

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

/* ---- driver state (sbb_task only) ---- */
static i2c_master_dev_handle_t s_dev;
static bool s_present;
static int64_t s_last_pkt_us;
static uint32_t s_last_std_ms;
static bool s_std_used;

/* ------------------------------------------------------------------------------------ */

static void gauge_pace(uint8_t reg)
{
    if ((reg <= G_RATE_LIMITED_LAST) && s_std_used) {
        const uint32_t el = sbb_now_ms() - s_last_std_ms;
        if (el < G_STD_MIN_GAP_MS) {
            sbb_sleep_service(G_STD_MIN_GAP_MS - el);
        }
    }
    const int64_t gap = esp_timer_get_time() - s_last_pkt_us;
    if (gap < (int64_t)G_TBUF_US) {
        esp_rom_delay_us((uint32_t)((int64_t)G_TBUF_US - gap));
    }
}

static void gauge_stamp(uint8_t reg)
{
    s_last_pkt_us = esp_timer_get_time();
    if (reg <= G_RATE_LIMITED_LAST) {
        s_last_std_ms = sbb_now_ms();
        s_std_used = true;
    }
}

/* One packet (write, or write-command + repeated-start read), with retries. */
static esp_err_t gauge_xfer(const uint8_t *w, size_t wlen, uint8_t *r, size_t rlen)
{
    esp_err_t err = ESP_ERR_INVALID_STATE;

    if (s_dev == NULL) {
        return err;
    }
    for (uint32_t attempt = 0U; attempt < G_RETRIES; attempt++) {
        gauge_pace(w[0]);
        err = sbb_i2c_xfer(s_dev, w, wlen, r, rlen);
        gauge_stamp(w[0]);
        if (err == ESP_OK) {
            break;
        }
        if (attempt == (G_RETRIES - 2U)) {
            sbb_i2c_recover();
        }
        sbb_sleep_service(10U * (attempt + 1U)); /* backoff 10, 20 ms */
    }
    return err;
}

static esp_err_t ctrl_cmd(uint16_t sub)
{
    const uint8_t w[3] = { G_CMD_CONTROL, (uint8_t)(sub & 0xFFU), (uint8_t)(sub >> 8) };
    return gauge_xfer(w, sizeof(w), NULL, 0U);
}

static esp_err_t read_word(uint8_t reg, uint16_t *val)
{
    uint8_t b[2] = { 0U, 0U };
    esp_err_t err = gauge_xfer(&reg, 1U, b, sizeof(b));
    if (err == ESP_OK) {
        *val = (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8)); /* little-endian */
    }
    return err;
}

/* Control() read subcommand: write subcommand, wait t(BUF), read 0x00/0x01 [DS Fig. p.12] */
static esp_err_t ctrl_read(uint16_t sub, uint16_t *val)
{
    esp_err_t err = ctrl_cmd(sub);
    if (err == ESP_OK) {
        err = read_word(G_CMD_CONTROL, val);
    }
    return err;
}

static esp_err_t write_byte(uint8_t reg, uint8_t v)
{
    const uint8_t w[2] = { reg, v };
    return gauge_xfer(w, sizeof(w), NULL, 0U);
}

/* Poll Flags() until (flags & mask) matches `want_set`, bounded by timeout. */
static esp_err_t wait_flags(uint16_t mask, bool want_set, uint32_t timeout_ms, uint16_t *flags_out)
{
    const uint32_t t0 = sbb_now_ms();
    uint16_t f = 0U;
    esp_err_t err;

    do {
        err = read_word(G_CMD_FLAGS, &f);
        if (err != ESP_OK) {
            return err;
        }
        if (((f & mask) != 0U) == want_set) {
            if (flags_out != NULL) {
                *flags_out = f;
            }
            return ESP_OK;
        }
    } while ((sbb_now_ms() - t0) < timeout_ms);
    if (flags_out != NULL) {
        *flags_out = f;
    }
    return ESP_ERR_TIMEOUT;
}

/* BlockDataControl()=0x00, DataClass()=subclass, DataBlock()=block [TRM §3.1 steps 4-6 p.15] */
static esp_err_t dm_select(uint8_t subclass, uint8_t block)
{
    esp_err_t err = write_byte(G_EXT_BLOCK_CONTROL, 0x00U);
    if (err == ESP_OK) {
        err = write_byte(G_EXT_DATA_CLASS, subclass);
    }
    if (err == ESP_OK) {
        err = write_byte(G_EXT_DATA_BLOCK, block);
    }
    if (err == ESP_OK) {
        sbb_sleep_service(G_DM_SETTLE_MS);
    }
    return err;
}

/* Read 32-byte block + checksum, verify consistency. */
static esp_err_t dm_read_block(uint8_t subclass, uint8_t block, uint8_t buf[SBB_DM_BLOCK_SIZE])
{
    esp_err_t err = ESP_FAIL;

    for (uint32_t attempt = 0U; attempt < 2U; attempt++) {
        uint8_t reg = G_EXT_BLOCK_DATA;
        uint8_t csum = 0U;

        err = dm_select(subclass, block);
        if (err == ESP_OK) {
            err = gauge_xfer(&reg, 1U, buf, SBB_DM_BLOCK_SIZE);
        }
        if (err == ESP_OK) {
            reg = G_EXT_BLOCK_CHECKSUM;
            err = gauge_xfer(&reg, 1U, &csum, 1U);
        }
        if (err == ESP_OK) {
            if (sbb_dm_checksum(buf) == csum) {
                return ESP_OK;
            }
            ESP_LOGW(TAG, "DM %u/%u read checksum mismatch (0x%02X vs 0x%02X)",
                     subclass, block, csum, sbb_dm_checksum(buf));
            err = ESP_ERR_INVALID_CRC;
        }
    }
    return err;
}

/* Read-modify-write one block; verify by reading it back. */
static esp_err_t dm_update_block(uint8_t subclass, uint8_t block, bool fresh_por, uint32_t *bytes_changed)
{
    uint8_t cur[SBB_DM_BLOCK_SIZE];
    uint8_t rb[SBB_DM_BLOCK_SIZE];
    uint8_t w[1U + SBB_DM_BLOCK_SIZE];
    size_t n_fields = 0U;
    esp_err_t err;
    int changed;

    err = dm_read_block(subclass, block, cur);
    if (err != ESP_OK) {
        return err;
    }
    changed = sbb_dm_patch_block(cur, subclass, block, s_dm_fields, ARRAY_LEN(s_dm_fields),
                                 fresh_por, false, &n_fields);
    if ((changed < 0) || (n_fields == 0U)) {
        return ESP_ERR_INVALID_ARG; /* table bug - caught by host test too */
    }
    if (bytes_changed != NULL) {
        *bytes_changed += (uint32_t)changed;
    }
    if (changed == 0) {
        return ESP_OK; /* already correct, nothing to write */
    }

    /* Incremental write of the whole block to 0x40..0x5F, then commit with the checksum:
     * "data is actually transferred ... when the correct checksum for the whole block is
     * written to BlockDataChecksum()" [TRM §3.1 step 11 p.15, §5.6 p.27]. The block
     * select from dm_read_block() is still active. */
    w[0] = G_EXT_BLOCK_DATA;
    memcpy(&w[1], cur, SBB_DM_BLOCK_SIZE);
    err = gauge_xfer(w, sizeof(w), NULL, 0U);
    if (err == ESP_OK) {
        err = write_byte(G_EXT_BLOCK_CHECKSUM, sbb_dm_checksum(cur));
    }
    if (err == ESP_OK) {
        sbb_sleep_service(G_DM_SETTLE_MS);
        err = dm_read_block(subclass, block, rb);
    }
    if ((err == ESP_OK) && (memcmp(rb, cur, SBB_DM_BLOCK_SIZE) != 0)) {
        ESP_LOGE(TAG, "DM %u/%u verify failed", subclass, block);
        err = ESP_ERR_INVALID_RESPONSE;
    }
    return err;
}

/* Read-only: bytes the table would change in the gauge's current data memory. Outside
 * CFGUPDATE (reads need UNSEALED only; any read failure is returned and the caller
 * reconfigures, so a gauge that refuses the read just gets the full write path). */
static esp_err_t gauge_config_diff(uint32_t *bytes)
{
    uint8_t cur[SBB_DM_BLOCK_SIZE];
    size_t n_fields = 0U;

    *bytes = 0U;
    for (size_t i = 0U; i < ARRAY_LEN(s_dm_blocks); i++) {
        const esp_err_t err = dm_read_block(s_dm_blocks[i].subclass, s_dm_blocks[i].block, cur);
        if (err != ESP_OK) {
            return err;
        }
        const int changed = sbb_dm_patch_block(cur, s_dm_blocks[i].subclass, s_dm_blocks[i].block,
                                               s_dm_fields, ARRAY_LEN(s_dm_fields), false, false,
                                               &n_fields);
        if (changed < 0) {
            return ESP_ERR_INVALID_ARG;
        }
        *bytes += (uint32_t)changed;
    }
    return ESP_OK;
}

/* exit_sub: SOFT_RESET after a POR / interrupted / forced config (initial OCV + resimulate),
 * EXIT_RESIM for in-place drift (no OCV, resimulate). */
static esp_err_t gauge_configure(bool fresh_por, uint16_t exit_sub)
{
    uint16_t flags = 0U;
    uint32_t bytes = 0U;
    esp_err_t err;
    esp_err_t exit_err;

    /* SET_CFGUPDATE, poll Flags[CFGUPMODE] [TRM §3.1 steps 2-3 p.15, §4.1.11 p.20] */
    err = ctrl_cmd(G_SUB_SET_CFGUPDATE);
    if (err == ESP_OK) {
        err = wait_flags(SBB_GAUGE_FLAG_CFGUPMODE, true, G_CFGMODE_TIMEOUT_MS, &flags);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gauge did not enter CFGUPDATE (%s, flags=0x%04X)", esp_err_to_name(err), flags);
        return err;
    }

    for (size_t i = 0U; (i < ARRAY_LEN(s_dm_blocks)) && (err == ESP_OK); i++) {
        err = dm_update_block(s_dm_blocks[i].subclass, s_dm_blocks[i].block, fresh_por, &bytes);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "DM %u/%u update failed: %s", s_dm_blocks[i].subclass,
                     s_dm_blocks[i].block, esp_err_to_name(err));
        }
    }

    /* Always leave CONFIG UPDATE mode (SOFT_RESET clears ITPOR+CFGUPMODE, resimulates)
     * [TRM §3.1 steps 12-13 p.15, §4.1.17 p.21]. On a partial write the DesignCapacity
     * marker will not match (POR path) or the diff will (drift path) and the next boot retries. */
    exit_err = ctrl_cmd(exit_sub);
    if (exit_err == ESP_OK) {
        exit_err = wait_flags(SBB_GAUGE_FLAG_CFGUPMODE, false, G_CFGMODE_TIMEOUT_MS, &flags);
    }
    if (exit_err != ESP_OK) {
        ESP_LOGE(TAG, "gauge did not leave CFGUPDATE (%s, flags=0x%04X)", esp_err_to_name(exit_err), flags);
    }
    ESP_LOGI(TAG, "gauge config: %lu DM bytes changed, exit=0x%04X, flags=0x%04X", (unsigned long)bytes,
             exit_sub, flags);
    return (err != ESP_OK) ? err : exit_err;
}

bool sbb_gauge_present(void)
{
    return s_present;
}

void sbb_gauge_boot(sbb_gauge_boot_t *out)
{
    uint16_t flags = 0U;
    uint16_t ctrl_status = 0U;
    uint16_t dcap = 0U;
    uint16_t v = 0U;
    esp_err_t err;

    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->cfg = SBB_GAUGE_CFG_FAILED;
    out->why = "none";

    if (s_dev == NULL) {
        err = sbb_i2c_add_device(G_ADDR, &s_dev);
        if (err != ESP_OK) {
            sbb_report_i2c_err(SBB_DEV_GAUGE, err);
            return;
        }
    }

    /* 0. Presence. U3 is powered from the cell (J2): with no cell it NACKs - a normal
     *    state. A quiet address probe avoids driver error spam and futile retries. */
    gauge_pace(0xFFU);                 /* t(BUF) only, not a standard command */
    err = sbb_i2c_probe(G_ADDR);
    gauge_stamp(0xFFU);
    if (err != ESP_OK) {
        if (err == ESP_ERR_TIMEOUT) {
            sbb_i2c_recover();         /* SDA/SCL held low (e.g. gauge brown-out) */
        }
        s_present = false;
        sbb_report_i2c_err(SBB_DEV_GAUGE, err);
        return;
    }

    /* 1. Identify */
    err = ctrl_read(G_SUB_DEVICE_TYPE, &out->device_type);
    if (err != ESP_OK) {
        s_present = false;
        sbb_report_i2c_err(SBB_DEV_GAUGE, err);
        return;
    }
    s_present = true;
    if (out->device_type != G_DEVICE_TYPE_EXPECTED) {
        ESP_LOGE(TAG, "unexpected gauge DEVICE_TYPE 0x%04X (want 0x%04X) - not configuring",
                 out->device_type, G_DEVICE_TYPE_EXPECTED);
        return;
    }

    /* 2. Decide whether gauge RAM needs (re)configuration */
    err = read_word(G_CMD_FLAGS, &flags);
    if (err == ESP_OK) {
        err = ctrl_read(G_SUB_CONTROL_STATUS, &ctrl_status);
    }
    if (err == ESP_OK) {
        err = read_word(G_EXT_DESIGN_CAPACITY, &dcap);
    }
    if (err != ESP_OK) {
        sbb_report_i2c_err(SBB_DEV_GAUGE, err);
        return;
    }
    /* A previous boot may have died between the last block commit and SOFT_RESET, leaving the
     * gauge in CONFIG UPDATE (gauging suspended until its 240 s timeout [TRM §2.4.3]). Exit it
     * now; ITPOR/DesignCapacity below then decide whether to rewrite. (review F4) */
    if ((flags & SBB_GAUGE_FLAG_CFGUPMODE) != 0U) {
        ESP_LOGW(TAG, "gauge found in CFGUPDATE at boot - sending SOFT_RESET");
        err = ctrl_cmd(G_SUB_SOFT_RESET);
        if (err == ESP_OK) {
            err = wait_flags(SBB_GAUGE_FLAG_CFGUPMODE, false, G_CFGMODE_TIMEOUT_MS, &flags);
        }
        if (err == ESP_OK) {
            err = read_word(G_EXT_DESIGN_CAPACITY, &dcap);
        }
        if (err != ESP_OK) {
            sbb_report_i2c_err(SBB_DEV_GAUGE, err);
            return;
        }
    }
    const bool fresh_por = ((flags & SBB_GAUGE_FLAG_ITPOR) != 0U);
    const bool marker_ok = (dcap == (uint16_t)CONFIG_SBB_GAUGE_DESIGN_CAPACITY_MAH);
#if CONFIG_SBB_GAUGE_FORCE_RECONFIG
    const bool force = true;
#else
    const bool force = false;
#endif
    const bool full_cfg = fresh_por || !marker_ok || force;
    uint32_t drift = 0U;

    out->why = fresh_por ? "por" : (!marker_ok ? "marker" : (force ? "force" : "none"));
    if (!full_cfg) {
        const esp_err_t derr = gauge_config_diff(&drift);
        if (derr != ESP_OK) {
            ESP_LOGW(TAG, "gauge DM diff failed (%s) - rewriting", esp_err_to_name(derr));
            drift = 1U;
        }
        if (drift != 0U) {
            out->why = "drift";
        }
    }
    ESP_LOGI(TAG, "gauge flags=0x%04X ctrl_status=0x%04X dcap=%u -> itpor=%d marker_ok=%d force=%d "
             "drift=%lu", flags, ctrl_status, dcap, (int)fresh_por, (int)marker_ok,
             (int)force, (unsigned long)drift);

    if (full_cfg || (drift != 0U)) {
        if ((ctrl_status & G_CTRL_STATUS_SS) != 0U) {
            /* Default after POR is UNSEALED [TRM §6.1.2 p.29]; we never seal. Do not guess keys. */
            ESP_LOGE(TAG, "gauge is SEALED - cannot configure");
            err = ESP_ERR_INVALID_STATE;
        } else {
            err = ESP_FAIL;
            const uint16_t exit_sub = full_cfg ? G_SUB_SOFT_RESET : G_SUB_EXIT_RESIM;
            for (uint32_t a = 0U; (a < G_CFG_ATTEMPTS) && (err != ESP_OK); a++) {
                err = gauge_configure(fresh_por, exit_sub);
            }
            /* SOFT_RESET reloads R_a RAM from the (unprogrammed, zero) R_a NVM, so a full
             * configuration is followed by one in-place pass that re-seeds what the reset
             * cleared (only zeroed LEARNED fields are written, so a learned Qmax is kept). */
            if ((err == ESP_OK) && full_cfg) {
                uint32_t again = 0U;
                err = gauge_config_diff(&again);
                if ((err == ESP_OK) && (again != 0U)) {
                    ESP_LOGI(TAG, "gauge: %lu bytes reset by SOFT_RESET - reseeding in place",
                             (unsigned long)again);
                    err = gauge_configure(false, G_SUB_EXIT_RESIM);
                }
            }
        }
        out->cfg = (err == ESP_OK) ? SBB_GAUGE_CFG_WRITTEN : SBB_GAUGE_CFG_FAILED;
    } else {
        out->cfg = SBB_GAUGE_CFG_KEPT;
    }

    /* 3. Read back identity + config marker for the BOOT event */
    if (read_word(G_EXT_DESIGN_CAPACITY, &out->design_capacity_mah) != ESP_OK) {
        out->cfg = SBB_GAUGE_CFG_FAILED;
    }
    if (ctrl_read(G_SUB_DM_CODE, &v) == ESP_OK) {
        out->dm_code = (uint8_t)(v & 0xFFU); /* DM Code is the LSB [TRM §4.1.4 p.19] */
    }
    if (ctrl_read(G_SUB_CHEM_ID, &out->chem_id) != ESP_OK) {
        out->chem_id = 0U;
    }
    if ((out->cfg == SBB_GAUGE_CFG_WRITTEN) &&
        (out->design_capacity_mah != (uint16_t)CONFIG_SBB_GAUGE_DESIGN_CAPACITY_MAH)) {
        ESP_LOGE(TAG, "DesignCapacity read-back %u != %u", out->design_capacity_mah,
                 (unsigned)CONFIG_SBB_GAUGE_DESIGN_CAPACITY_MAH);
        out->cfg = SBB_GAUGE_CFG_FAILED;
    }
    if (out->chem_id != G_CHEM_ID_EXPECTED) {
        ESP_LOGW(TAG, "CHEM_ID 0x%04X (expected 0x%04X for -G1A)", out->chem_id, G_CHEM_ID_EXPECTED);
    }
    if (out->dm_code != G_DM_CODE_EXPECTED) {
        ESP_LOGW(TAG, "DM_CODE 0x%02X (expected 0x%02X for -G1A)", out->dm_code, G_DM_CODE_EXPECTED);
    }

    /* 4. Battery presence. BAT_INSERT sets [BAT_DET] when battery detection is host-driven
     *    [TRM §4.1.7 p.20, Table 2-2 p.13]. Sent at most once per boot. */
    if ((read_word(G_CMD_FLAGS, &flags) == ESP_OK) && ((flags & SBB_GAUGE_FLAG_BAT_DET) == 0U)) {
        ESP_LOGW(TAG, "BAT_DET=0 -> sending BAT_INSERT");
        if (ctrl_cmd(G_SUB_BAT_INSERT) != ESP_OK) {
            ESP_LOGW(TAG, "BAT_INSERT failed");
        }
    }
}

esp_err_t sbb_gauge_poll(sbb_gauge_data_t *out)
{
    /* One incremental read 0x02..0x21 (32 bytes) = Temperature .. StateOfHealth
     * [TRM Table 4-1 p.17]; reads below 0x6B never NACK [DS 8.5.4.1 p.11]. */
    uint8_t reg = G_CMD_TEMPERATURE;
    uint8_t b[(G_CMD_STATE_OF_HEALTH + 2U) - G_CMD_TEMPERATURE];
    esp_err_t err;

    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    err = gauge_xfer(&reg, 1U, b, sizeof(b));
    if (err != ESP_OK) {
        s_present = false;
        return err;
    }
    s_present = true;
#define W(addr)  ((uint16_t)((uint16_t)b[(addr) - G_CMD_TEMPERATURE] | \
                             ((uint16_t)b[(addr) + 1U - G_CMD_TEMPERATURE] << 8)))
    out->temp_raw_dk     = W(0x02U);            /* Temperature(), 0.1 K */
    out->voltage_mv      = W(0x04U);            /* Voltage(), mV */
    out->flags           = W(0x06U);            /* Flags() */
    out->remaining_mah   = W(0x0CU);            /* RemainingCapacity(), mAh */
    out->full_charge_mah = W(0x0EU);            /* FullChargeCapacity(), mAh */
    out->current_ma      = (int16_t)W(0x10U);   /* AverageCurrent(), signed mA */
    out->power_mw        = (int16_t)W(0x18U);   /* AveragePower(), signed mW */
    out->soc_pct         = W(0x1CU);            /* StateOfCharge(), % */
    out->soh_pct         = b[0x20U - G_CMD_TEMPERATURE];  /* SOH % [TRM §4.15 p.24] */
    out->soh_status      = b[0x21U - G_CMD_TEMPERATURE];  /* SOH status */
#undef W
    return ESP_OK;
}

esp_err_t sbb_gauge_learn_read(sbb_gauge_learn_t *out)
{
    uint8_t blk[SBB_DM_BLOCK_SIZE];
    esp_err_t err;

    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    err = ctrl_read(G_SUB_CONTROL_STATUS, &out->ctrl_status);
    if (err == ESP_OK) {
        err = dm_read_block(SC_STATE, 0, blk);       /* Qmax Cell 0 @0 (I2), Update Status @2 */
    }
    if (err == ESP_OK) {
        out->qmax_raw = (int16_t)sbb_dm_get(blk, 0U, 2U, true);
        out->update_status = blk[2];
        err = dm_read_block(SC_RA_RAM, 0, blk);
    }
    if (err == ESP_OK) {
        for (uint32_t i = 0U; i < SBB_GAUGE_RA_POINTS; i++) {
            out->ra[i] = (int16_t)sbb_dm_get(blk, (uint8_t)(2U * i), 2U, true);
        }
    }
    return err;
}
