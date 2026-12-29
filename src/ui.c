/* Three digits, three keys: normal display, fault codes and the parameter menu. */
#include "app.h"
#include <string.h>

enum { S_RUN, S_LIST, S_EDIT, S_LEARN };
enum { P_TAPS, P_FIRST, P_REV, P_FAULT, P_ADDR, P_BAUD, P_PAR, P_SETTLE, P_STUCK, P_CAL4, P_CAL20, P_LEARN, P_RESET, P_COUNT };
static const struct { int16_t lo, hi; } LIM[P_COUNT] = {
    {2, MAX_TAPS}, {-99, 99}, {0, 1}, {0, 2}, {1, 247}, {0, 3}, {0, 2}, {1, 50}, {2, 600}, {-99, 250}, {-99, 600}, {0, 0}, {0, 1}
};
#define MENU_MS  3000u
#define SAVE_MS  1500u
#define IDLE_MS  60000u

/*                              0     1     2     3     4     5     6     7     8     9 */
static const uint8_t FONT[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
#define G_MINUS 0x40
#define G_E 0x79
#define G_L 0x38
#define G_P 0x73
#define G_r 0x50
#define G_DP 0x80

void seg_number(seg_t *s, int v)
{
    bool neg = v < 0;
    unsigned a = (unsigned)(neg ? -v : v);
    memset(s, 0, sizeof *s);
    if (a > (neg ? 99u : 999u)) { s->digit[0] = s->digit[1] = s->digit[2] = G_MINUS; return; }
    int k = 2;
    do { s->digit[k--] = FONT[a % 10]; a /= 10; } while (a);
    if (neg) s->digit[k] = G_MINUS;
}

void ui_init(ui_t *u) { memset(u, 0, sizeof *u); }

static int32_t get(const config_t *c, uint8_t i)
{
    switch (i) {
    case P_TAPS:   return c->taps;
    case P_FIRST:  return c->first;
    case P_REV:    return c->reverse;
    case P_FAULT:  return c->fault_mode;
    case P_ADDR:   return c->address;
    case P_BAUD:   return c->baud;
    case P_PAR:    return c->parity;
    case P_SETTLE: return c->settle_ms / 100;
    case P_STUCK:  return c->stuck_s;
    case P_CAL4:   return ((int32_t)c->duty4 - DUTY4_NOM) / 4;
    case P_CAL20:  return ((int32_t)c->duty20 - DUTY20_NOM) / 4;
    default:       return 0;
    }
}

static void set(config_t *c, uint8_t i, int32_t v)
{
    switch (i) {
    case P_TAPS:   if (c->taps != v) c->table_ok = 0; c->taps = (uint8_t)v; break;      /* a learned table fits one tap count only */
    case P_FIRST:  c->first = (int8_t)v; break;
    case P_REV:    if (c->reverse != v) c->table_ok = 0; c->reverse = (uint8_t)v; break;
    case P_FAULT:  c->fault_mode = (uint8_t)v; break;
    case P_ADDR:   c->address = (uint8_t)v; break;
    case P_BAUD:   c->baud = (uint8_t)v; break;
    case P_PAR:    c->parity = (uint8_t)v; break;
    case P_SETTLE: c->settle_ms = (uint16_t)(v * 100); break;
    case P_STUCK:  c->stuck_s = (uint16_t)v; break;
    case P_CAL4:   c->duty4 = (uint16_t)(DUTY4_NOM + v * 4); break;
    case P_CAL20:  c->duty20 = (uint16_t)(DUTY20_NOM + v * 4); break;
    case P_RESET:  if (v) config_default(c); break;
    default: break;
    }
}

int32_t ui_loop_duty(const ui_t *u)
{
    if (u->state != S_EDIT) return -1;
    if (u->item == P_CAL4) return DUTY4_NOM + u->value * 4;
    if (u->item == P_CAL20) return DUTY20_NOM + u->value * 4;
    return -1;
}

static void step(ui_t *u, int d)
{
    if (u->state == S_LIST) u->item = (uint8_t)((u->item + P_COUNT + d) % P_COUNT);
    if (u->state == S_EDIT) {
        int32_t v = u->value + d;
        if (v < LIM[u->item].lo) v = LIM[u->item].lo;
        if (v > LIM[u->item].hi) v = LIM[u->item].hi;
        u->value = v;
    }
}

/* Put only the items changed here on top of the settings active now: a Modbus write made meanwhile is not undone. */
static bool merge(const ui_t *u, config_t *c)
{
    config_t n = *c;
    if (u->edited & 1u << P_RESET) config_default(&n);
    for (uint8_t i = 0; i < P_RESET; i++)
        if (u->edited & 1u << i) set(&n, i, get(&u->edit, i));
    if (!config_valid(&n)) return false;
    n.commissioned = 1;                                     /* saving from the menu confirms the settings */
    *c = n;
    return true;
}

uint8_t ui_keys(ui_t *u, config_t *c, uint8_t raw, uint32_t now)
{
    uint8_t req = UI_NONE;
    if (raw != u->last_raw) { u->last_raw = raw; u->raw_ms = now; }
    uint8_t old = u->stable;
    if (now - u->raw_ms >= 25) u->stable = u->last_raw;
    uint8_t down = u->stable & (uint8_t)~old, up = old & (uint8_t)~u->stable;
    if (u->stable) u->idle_ms = now;
    if (down) { u->press_ms = now; u->repeat_ms = now + 500; u->held = false; }

    if (u->state == S_LEARN) {
        if ((u->stable & K_ENT) && !u->held && now - u->press_ms >= SAVE_MS) { u->held = true; u->state = S_RUN; return UI_LEARN_STOP; }
        return (up & K_ENT) && !u->held ? UI_LEARN_OK : UI_NONE;
    }
    if (u->state != S_RUN && now - u->idle_ms > IDLE_MS) { u->state = S_RUN; return UI_NONE; }      /* forgotten menu: nothing saved */

    if ((down & K_UP) && u->state != S_RUN) step(u, 1);
    if ((down & K_DN) && u->state != S_RUN) step(u, -1);
    if ((u->stable & (K_UP | K_DN)) && !down && (int32_t)(now - u->repeat_ms) >= 0) {
        uint32_t held = now - u->press_ms;
        u->repeat_ms = now + (held > 3000 ? 15 : 90);
        step(u, u->stable & K_UP ? 1 : -1);
    }
    if ((u->stable & K_ENT) && !u->held) {
        uint32_t t = now - u->press_ms;
        if (u->state == S_RUN && t >= MENU_MS) { u->held = true; u->state = S_LIST; u->item = 0; u->edit = *c; u->edited = 0; }
        else if (u->state == S_LIST && t >= SAVE_MS) {
            u->held = true;
            u->state = S_RUN;
            if (merge(u, c)) req = UI_SAVE;
        }
    }
    if ((up & K_ENT) && !u->held) {
        if (u->state == S_LIST) {
            if (u->item == P_LEARN) { if (!u->edited) { u->state = S_LEARN; req = UI_LEARN; } }      /* unsaved edits first have to be saved */
            else { u->value = get(&u->edit, u->item); u->state = S_EDIT; }
        } else if (u->state == S_EDIT) {
            set(&u->edit, u->item, u->value);
            if (u->item == P_RESET) { if (u->value) u->edited = 0; }      /* items edited later still apply on top of the defaults */
            if (u->item != P_RESET || u->value) u->edited |= 1u << u->item;
            u->state = S_LIST;
        }
    }
    return req;
}

void ui_draw(const ui_t *u, const config_t *c, const tap_t *t, uint8_t fault, uint32_t now, seg_t *s)
{
    if (u->state == S_LIST) {
        seg_number(s, u->item + 1);
        s->digit[0] = u->item == P_LEARN ? G_L : u->item == P_RESET ? G_r : G_P;
        if (u->item < 9) s->digit[1] = FONT[0];
        return;
    }
    if (u->state == S_EDIT) {
        seg_number(s, u->value);
        if (now / 300 % 2) s->digit[2] |= G_DP;                 /* blinking point: value is being edited */
        return;
    }
    if (t->learning) {
        seg_number(s, t->learn_n);
        s->digit[0] = G_L;
        if (learn_ready(t, c) && now / 300 % 2) s->digit[1] = s->digit[2] = 0;      /* blinking: confirm with ENT at the last tap */
        return;
    }
    if (fault != F_NONE && (!t->have_tap || now / 1000 % 3 != 2)) {        /* E05 for 2 s, last known tap with points for 1 s */
        seg_number(s, fault);
        s->digit[0] = G_E;
        if (fault < 10) s->digit[1] = FONT[0];
        return;
    }
    if (!t->have_tap) { s->digit[0] = s->digit[1] = s->digit[2] = G_MINUS; return; }
    seg_number(s, tap_number(c, t->tap));
    if (!t->valid || t->moving) for (int i = 0; i < 3; i++) s->digit[i] |= G_DP;       /* stale value */
}
