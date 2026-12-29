/* TP-100 tap position indicator. Hardware-independent application logic (also compiled on the PC by test/). */
#ifndef APP_H
#define APP_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FW_VERSION   100          /* 1.00 */
#define MAX_TAPS     35
#define ADC_FULL     65520        /* 12 bit, 256x oversampled, shifted by 4 */

/* ---------------------------------------------------------------- configuration */
enum { FAULT_LOW_2MA, FAULT_HIGH_22MA, FAULT_HOLD };
typedef struct {
    uint8_t  address;             /* Modbus 1..247 */
    uint8_t  baud;                /* 0=9600 1=19200 2=38400 3=115200 */
    uint8_t  parity;              /* 0=8N1(2 stop) 1=8E1 2=8O1 */
    uint8_t  taps;                /* 2..35 */
    int8_t   first;               /* number shown for the first tap, -99..99 */
    uint8_t  reverse;             /* 1: HI terminal is the first tap */
    uint8_t  fault_mode;
    uint8_t  table_ok;            /* learned table valid */
    uint8_t  commissioned;        /* somebody has confirmed the number of taps */
    uint16_t settle_ms;           /* a new tap must be stable this long */
    uint16_t stuck_s;             /* between two taps longer than this: mechanism stuck */
    uint16_t duty4, duty20;       /* PWM duty (of 65536) that gives exactly 4.000 and 20.000 mA */
    uint16_t table[MAX_TAPS];     /* learned ratios, 0..65535 */
} config_t;
void config_default(config_t *c);
bool config_valid(const config_t *c);

/* ---------------------------------------------------------------- tap measurement */
enum { F_NONE, F_HI_OPEN, F_COM_OPEN, F_LO_OPEN, F_SHORT, F_STUCK, F_LOOP_OPEN, F_EEPROM, F_NO_SIGNAL, F_COM_SHORT, F_SETUP };   /* shown as E01.. */
typedef struct { uint16_t hi, com, lo; } frame_t;
typedef struct {
    bool     valid;               /* tap is confirmed; during a change it stays true until the stuck deadline */
    bool     moving;              /* the wiper has left the confirmed tap: the value is the last known one */
    uint8_t  tap;                 /* confirmed index 0..taps-1 */
    uint8_t  fault;               /* measurement fault, F_NONE..F_STUCK */
    uint16_t ratio;               /* last (COM-LO)/(HI-LO), 0..65535 */
    uint32_t chain_ohm;
    uint32_t ops;                 /* completed tap changes */
    bool     changed;             /* set for one call when a change was confirmed */
    uint8_t  from;
    bool     low_range;           /* requested range: Q1 on */
    /* private */
    bool     have_tap;
    bool     want_diag;           /* ask the board for a diagnosis now instead of at the next 2 s slot */
    uint8_t  cand, open_last;
    uint32_t cand_ms, move_ms, short_ms, outside_ms, open_ms, diag_ms;
    bool     diag_seen, shorted, outside;
    /* learning */
    uint8_t  learn_n;             /* taps recorded; taps + 1 = more contacts seen than configured */
    bool     learning, learn_still;
    uint16_t learn_ratio;
    uint32_t learn_ms;
} tap_t;
void tap_init(tap_t *t, uint32_t ops);
/* normal sample: COM_BIAS high impedance. low = range that was active. */
void tap_sample(tap_t *t, const config_t *c, const frame_t *f, bool low, uint32_t now);
/* diagnosis: f in the high range without bias, com_h / com_l with COM_BIAS driven high / low */
void tap_diagnose(tap_t *t, const config_t *c, const frame_t *f, uint16_t com_h, uint16_t com_l, uint32_t now);
void tap_remap(tap_t *t);                    /* settings changed the meaning of the ratio: forget the tap, keep the counter */
void tap_lost(tap_t *t);                     /* the converter failed: nothing measured is trusted */
void learn_start(tap_t *t);
bool learn_ready(const tap_t *t, const config_t *c);     /* table complete and plausible, changer resting on its last entry: the operator may confirm */
bool learn_accept(tap_t *t, config_t *c);    /* only when ready: puts the table into c and ends learning */
int  tap_number(const config_t *c, uint8_t tap);

/* ---------------------------------------------------------------- 4-20 mA */
#define DUTY4_NOM    10584        /* 65536 * 4 / 25 mA, divided by 0.99078 (1 M + 9.1 M load on the filter) */
#define DUTY20_NOM   52917
bool     config_same_map(const config_t *a, const config_t *b);
uint32_t loop_target_ua(const config_t *c, const tap_t *t, bool fault);
uint16_t loop_duty(const config_t *c, uint32_t ua);

/* ---------------------------------------------------------------- helpers */
uint16_t crc16(const uint8_t *p, uint32_t n);          /* Modbus polynomial */
typedef struct { uint8_t yy, mo, dd, hh, mi, ss, wd; } caltime_t;      /* yy = years since 2000, wd 1=Monday */
void     unix_to_cal(uint32_t t, caltime_t *c);
uint32_t cal_to_unix(const caltime_t *c);

/* ---------------------------------------------------------------- non-volatile store (AT24C256) */
#define EE_SIZE      32768u
#define EE_PAGE      64u
#define LOG_BASE     0x400u
#define LOG_REC      32u
#define LOG_SLOTS    ((EE_SIZE - LOG_BASE) / LOG_REC)
enum { EV_TAP = 1, EV_FAULT, EV_CLEAR, EV_BOOT, EV_CONFIG, EV_BASE };
typedef struct { uint32_t seq, time, ops; uint8_t type; int16_t from, to; bool time_ok; } event_t;
typedef struct {
    uint32_t next_seq, ops, count, cfg_seq;
    bool ok;                      /* EEPROM answers */
    bool cfg_ok;                  /* a verified settings copy exists: the unit has been commissioned */
    bool have_last;               /* last_tap = tap number in the newest tap or power-up record */
    int16_t last_tap;
} store_t;
/* supplied by the board (or by the test): return false on bus error */
bool ee_read(uint32_t addr, uint8_t *buf, uint32_t n);
bool ee_write(uint32_t addr, const uint8_t *buf, uint32_t n);          /* never crosses a 64 byte page */
void ee_idle(void);                                                    /* watchdog kick during long scans */
bool store_load(store_t *s, config_t *c);              /* false: EEPROM not answering; c gets defaults when no valid copy */
bool store_config(store_t *s, const config_t *c);
bool store_event(store_t *s, event_t *e);              /* fills seq */
bool store_get(const store_t *s, uint32_t back, event_t *e);           /* 0 = newest */

/* ---------------------------------------------------------------- Modbus RTU slave */
typedef struct {
    bool (*read_input)(uint16_t reg, uint16_t *v);
    bool (*read_hold)(uint16_t reg, uint16_t *v);
    bool (*write_range)(uint16_t reg, uint16_t n);                     /* may these registers be written in one request? */
    uint8_t (*write_hold)(uint16_t reg, uint16_t v, bool commit);      /* 0 ok, 2 illegal address, 3 illegal value, 4 device failure */
} mb_map_t;
uint32_t modbus_handle(const mb_map_t *m, uint8_t address, uint8_t *buf, uint32_t len, uint32_t max);     /* returns reply length, 0 = silent */

/* ---------------------------------------------------------------- front panel */
enum { K_UP = 1, K_DN = 2, K_ENT = 4 };
typedef struct { uint8_t digit[3]; } seg_t;             /* bit0=A .. bit6=G, bit7=DP ; digit[0] = left */
typedef struct {
    uint8_t  state, item, stable, last_raw;
    bool     held;                /* long press already used */
    uint32_t raw_ms, press_ms, repeat_ms, idle_ms;
    int32_t  value;
    config_t edit;
    uint32_t edited;              /* items changed in this menu session */
} ui_t;
enum { UI_NONE, UI_SAVE, UI_LEARN, UI_LEARN_STOP, UI_LEARN_OK };
void ui_init(ui_t *u);
/* c = active settings; with UI_SAVE or UI_LEARN it holds the new ones for the caller to apply */
uint8_t ui_keys(ui_t *u, config_t *c, uint8_t raw, uint32_t now);
int32_t ui_loop_duty(const ui_t *u);                                   /* duty forced by the calibration items, -1 = none */
void ui_draw(const ui_t *u, const config_t *c, const tap_t *t, uint8_t fault, uint32_t now, seg_t *s);
void seg_number(seg_t *s, int v);
#endif
