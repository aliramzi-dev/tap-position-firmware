/* Tap position from the three wire voltages, open wire diagnosis, learning of unequal chains. */
#include "app.h"
#include <string.h>

#define R_LOW_MOHM   97915u       /* 100 ohm parallel 4.7 kohm */
#define R_HIGH_MOHM  4700000u
#define V_COUNTS(mv) ((uint32_t)(mv) * ADC_FULL / 3300u)
#define NO_CURRENT   V_COUNTS(60) /* LO below this in the high range: an end wire is open */
#define MIN_SPAN     V_COUNTS(30)
#define TO_HIGH_OHM  4000u
#define TO_LOW_OHM   3000u
#define OPEN_END_MS  3000u
#define OPEN_COM_MS  5000u        /* longer: a break-before-make selector opens COM during every change */
#define SHORT_MS     2500u
#define OUTSIDE      V_COUNTS(20) /* COM this far outside LO..HI cannot come from the chain */
#define OUTSIDE_MS   1000u
#define MIN_DROP     V_COUNTS(200) /* D17 drops at least this much while it carries the chain current */
#define CONFIRM_MS   2000u        /* diagnosis and polling time on top of the settling time */
#define LEARN_MS     1000u
#define LEARN_END    20000u       /* ends may be 30 % off because of cable resistance */

static uint16_t rec[MAX_TAPS];

/* signed: t0 may be one tick ahead because 0 is reserved for "not running" */
static bool since(uint32_t now, uint32_t t0, uint32_t ms) { return (int32_t)(now - t0) >= (int32_t)ms; }
static uint32_t dist(uint16_t a, uint16_t b) { return a > b ? (uint32_t)(a - b) : (uint32_t)(b - a); }
static bool is_open(uint8_t f) { return f == F_HI_OPEN || f == F_LO_OPEN || f == F_COM_OPEN; }

void tap_init(tap_t *t, uint32_t ops)
{
    memset(t, 0, sizeof *t);
    t->ops = ops;
    t->low_range = true;
    t->cand = 0xFF;
    t->want_diag = true;
}

int tap_number(const config_t *c, uint8_t tap) { return c->first + tap; }

static uint16_t step_ratio(const config_t *c, uint8_t i)
{
    if (c->table_ok) return c->table[i];
    uint32_t k = c->reverse ? (uint32_t)(c->taps - 1 - i) : i;
    return (uint16_t)((k * 65535u + (c->taps - 1u) / 2u) / (c->taps - 1u));
}

/* index of the step the ratio belongs to, 0xFF when it lies between two steps */
static uint8_t find_step(const config_t *c, uint16_t r)
{
    uint8_t best = 0;
    uint32_t bd = 0xFFFFFFFFu, gap = 65535u;
    for (uint8_t i = 0; i < c->taps; i++) {
        uint32_t d = dist(r, step_ratio(c, i));
        if (d < bd) { bd = d; best = i; }
    }
    if (best > 0) gap = dist(step_ratio(c, best), step_ratio(c, (uint8_t)(best - 1)));
    if (best + 1 < c->taps) {
        uint32_t g = dist(step_ratio(c, best), step_ratio(c, (uint8_t)(best + 1)));
        if (g < gap) gap = g;
    }
    return bd * 100u <= gap * 35u ? best : 0xFF;            /* within +-0.35 step */
}

static uint32_t mark(uint32_t now) { return now ? now : 1u; }       /* 0 = timer not running */

/* the wiper left the confirmed contact (or never was on one); the deadline runs until a tap is proven again */
static void leave(tap_t *t, uint32_t now)
{
    t->moving = true;
    if (!t->move_ms) t->move_ms = mark(now);
}

static void fault(tap_t *t, uint8_t f)
{
    t->fault = f;
    t->valid = false;
    t->cand = 0xFF;
}

static void deadline(tap_t *t, const config_t *c, uint32_t now)
{
    uint32_t lim = c->stuck_s * 1000u, need = c->settle_ms + CONFIRM_MS;
    if (lim < need) lim = need;                             /* a normal change must be able to finish */
    /* a wire that is being checked decides first, but not for ever: alternating symptoms must not hold an old value */
    if (t->open_last != F_NONE) lim += OPEN_COM_MS + CONFIRM_MS;
    if (t->have_tap && t->move_ms && t->fault == F_NONE && since(now, t->move_ms, lim)) fault(t, F_STUCK);
}

void tap_remap(tap_t *t)
{
    t->valid = t->have_tap = t->moving = t->changed = t->learning = t->diag_seen = false;
    t->move_ms = t->short_ms = t->outside_ms = 0;
    t->cand = 0xFF;
    t->want_diag = true;
    if (!is_open(t->fault)) t->fault = F_NONE;
}

void tap_lost(tap_t *t)
{
    t->valid = t->diag_seen = false;
    t->cand = 0xFF;
    t->learn_ms = t->short_ms = t->outside_ms = 0;
    if (t->fault == F_NONE) t->fault = F_NO_SIGNAL;
}

/* a candidate (or a ratio to learn) counts only when the COM wire was proven connected after it appeared */
static bool proven(tap_t *t, uint32_t t0)
{
    if (t->diag_seen && (int32_t)(t->diag_ms - t0) >= 0) return true;
    t->want_diag = true;
    return false;
}

static uint32_t mean_step(const config_t *c) { return 65535u / (c->taps - 1u); }

static void learn_sample(tap_t *t, const config_t *c, uint32_t now)
{
    if (dist(t->ratio, t->learn_ratio) > mean_step(c) / 6u || !t->learn_ms) {
        t->learn_ratio = t->ratio;
        t->learn_ms = now | 1u;
        t->learn_still = false;
        return;
    }
    if (!since(now, t->learn_ms, LEARN_MS) || !proven(t, t->learn_ms)) return;
    t->learn_still = true;
    if (t->learn_n > c->taps) return;
    uint32_t d = t->learn_n ? dist(t->learn_ratio, rec[t->learn_n - 1]) : 65535u;
    if (d <= mean_step(c) / 6u) return;                     /* still the same contact */
    /* a real step is at least a third of the mean step; a rest in between, or one contact too many, spoils the run */
    if (d <= mean_step(c) / 3u || t->learn_n == c->taps) { t->learn_n = c->taps + 1u; return; }
    rec[t->learn_n++] = t->learn_ratio;
}

void tap_sample(tap_t *t, const config_t *c, const frame_t *f, bool low, uint32_t now)
{
    t->changed = false;
    if (is_open(t->fault)) return;                          /* only a diagnosis clears these */
    deadline(t, c, now);
    if (f->lo < NO_CURRENT) {                               /* large chain in the low range, or no current at all */
        t->cand = 0xFF;
        t->learn_ms = t->short_ms = t->outside_ms = 0;
        if (low) t->low_range = false;
        else { t->want_diag = true; leave(t, now); }
        return;
    }
    int32_t span = (int32_t)f->hi - f->lo, w = (int32_t)f->com - f->lo;
    if (span < (int32_t)MIN_SPAN) {
        if (!low) { t->low_range = true; return; }          /* too small for this range, not yet a short */
        leave(t, now);
        t->cand = 0xFF;
        t->learn_ms = t->outside_ms = 0;
        if (!t->short_ms) t->short_ms = mark(now);
        if (since(now, t->short_ms, SHORT_MS)) fault(t, F_SHORT);
        return;
    }
    t->short_ms = 0;
    /* HI must sit below the supply by the drop of D17 and R22. A COM wire touching 3.3 V feeds HI backwards through the chain. */
    int32_t drop = (int32_t)ADC_FULL - f->hi - (int32_t)((uint64_t)f->lo * 100000u / (low ? R_LOW_MOHM : R_HIGH_MOHM));
    if (w < -(int32_t)OUTSIDE || w > span + (int32_t)OUTSIDE || drop < (int32_t)MIN_DROP) {      /* COM shorted to ground or to a supply */
        leave(t, now);
        t->cand = 0xFF;
        t->learn_ms = 0;
        t->diag_seen = false;
        if (!t->outside_ms) t->outside_ms = mark(now);
        if (since(now, t->outside_ms, OUTSIDE_MS)) fault(t, F_COM_SHORT);
        return;
    }
    t->outside_ms = 0;
    if (w < 0) w = 0;
    if (w > span) w = span;
    t->ratio = (uint16_t)(((uint64_t)(uint32_t)w * 65535u + (uint32_t)span / 2u) / (uint32_t)span);
    t->chain_ohm = (uint32_t)((uint64_t)(uint32_t)span * (low ? R_LOW_MOHM : R_HIGH_MOHM) / f->lo / 1000u);
    if (t->chain_ohm > TO_HIGH_OHM) t->low_range = false;
    if (t->chain_ohm < TO_LOW_OHM) t->low_range = true;
    if (t->learning) { learn_sample(t, c, now); return; }

    uint8_t s = find_step(c, t->ratio);
    if (!t->have_tap || s != t->tap) leave(t, now);
    if (s == 0xFF) { t->cand = 0xFF; return; }
    if (s != t->cand) { t->cand = s; t->cand_ms = now; }
    if (!since(now, t->cand_ms, c->settle_ms)) return;
    if ((!t->valid || t->moving) && !proven(t, t->cand_ms)) return;
    t->move_ms = 0;
    t->moving = false;
    t->fault = F_NONE;
    if (!t->have_tap) { t->have_tap = true; t->tap = s; }
    else if (s != t->tap) { t->from = t->tap; t->tap = s; t->ops++; t->changed = true; }
    t->valid = true;
}

void tap_diagnose(tap_t *t, const config_t *c, const frame_t *f, uint16_t com_h, uint16_t com_l, uint32_t now)
{
    (void)c;
    uint8_t open = F_NONE;
    t->want_diag = false;
    if (f->lo < NO_CURRENT) open = f->com > ADC_FULL / 2 ? F_LO_OPEN : F_HI_OPEN;
    else if (com_h > com_l && (uint32_t)(com_h - com_l) > ADC_FULL / 2) open = F_COM_OPEN;   /* COM follows the 100 k bias */
    if (open != F_NONE) {
        if (open != t->open_last) { t->open_last = open; t->open_ms = now; }
        if (since(now, t->open_ms, open == F_COM_OPEN ? OPEN_COM_MS : OPEN_END_MS)) {
            fault(t, open);
        } else t->want_diag = true;                         /* keep looking until it is sure */
        leave(t, now);
        t->learn_ms = t->short_ms = t->outside_ms = 0;
        t->cand = 0xFF;                                     /* new dwell, so an earlier proof does not count any more */
        return;
    }
    t->open_last = F_NONE;
    t->diag_seen = true;
    t->diag_ms = now;
    if (is_open(t->fault)) {                                /* repaired: the tap has to be confirmed again */
        t->fault = F_NONE;
        t->move_ms = 0;
        t->cand = 0xFF;
    }
}

/* The operator runs the changer once from the first to the last tap; every ratio that stays still is recorded. */
void learn_start(tap_t *t)
{
    t->learning = true;
    t->learn_n = 0;
    t->learn_ms = 0;
    t->valid = false;
    t->cand = 0xFF;                                         /* after a cancelled run the tap is confirmed afresh */
}

bool learn_ready(const tap_t *t, const config_t *c)
{
    if (!t->learning || t->learn_n != c->taps || !t->learn_still || !t->learn_ms) return false;
    uint16_t a = rec[0], z = rec[c->taps - 1u];
    bool up = z > a;
    if (dist(t->ratio, z) > mean_step(c) / 6u) return false;                           /* live value, not only the dwell reference, is on the last entry */
    if ((up ? a : z) > LEARN_END || (up ? z : a) < 65535u - LEARN_END) return false;   /* both ends of the chain must have been seen */
    for (uint8_t i = 1; i < c->taps; i++)
        if ((rec[i] > rec[i - 1]) != up) return false;      /* went back and forth */
    return true;
}

bool learn_accept(tap_t *t, config_t *c)
{
    if (!learn_ready(t, c)) return false;
    t->learning = false;
    t->cand = 0xFF;
    t->move_ms = 0;
    memset(c->table, 0, sizeof c->table);
    memcpy(c->table, rec, c->taps * sizeof rec[0]);
    c->table_ok = 1;
    return true;
}
