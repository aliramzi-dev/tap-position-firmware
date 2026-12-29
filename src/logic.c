/* Configuration limits, loop current, CRC and calendar arithmetic. */
#include "app.h"
#include <string.h>

void config_default(config_t *c)
{
    memset(c, 0, sizeof *c);
    c->address = 1;
    c->baud = 1;
    c->parity = 1;
    c->taps = 19;
    c->first = 1;
    c->settle_ms = 500;
    c->stuck_s = 10;
    c->duty4 = DUTY4_NOM;
    c->duty20 = DUTY20_NOM;
}

bool config_valid(const config_t *c)
{
    if (c->address < 1 || c->address > 247 || c->baud > 3 || c->parity > 2 || c->taps < 2 || c->taps > MAX_TAPS) return false;
    if (c->first < -99 || c->first > 99 || c->reverse > 1 || c->commissioned > 1 || c->fault_mode > FAULT_HOLD || c->table_ok > 1) return false;
    if (c->settle_ms < 100 || c->settle_ms > 5000 || c->stuck_s < 2 || c->stuck_s > 600) return false;
    if (c->duty4 < 9500 || c->duty4 > 11700 || c->duty20 < 49500 || c->duty20 > 56500) return false;
    if (c->table_ok) {
        bool up = c->table[c->taps - 1] > c->table[0];
        for (uint8_t i = 1; i < c->taps; i++)
            if (c->table[i] == c->table[i - 1] || (c->table[i] > c->table[i - 1]) != up) return false;
    }
    return true;
}

bool config_same_map(const config_t *a, const config_t *b)
{
    return a->taps == b->taps && a->first == b->first && a->reverse == b->reverse && a->table_ok == b->table_ok &&
           (!a->table_ok || !memcmp(a->table, b->table, a->taps * sizeof a->table[0]));
}

uint32_t loop_target_ua(const config_t *c, const tap_t *t, bool fault)
{
    if (t->have_tap && t->tap >= c->taps) return c->fault_mode == FAULT_HIGH_22MA ? 22000 : 2000;
    if (fault || !t->valid) {
        if (c->fault_mode == FAULT_HIGH_22MA) return 22000;
        if (c->fault_mode == FAULT_LOW_2MA || !t->have_tap) return 2000;
    }
    return 4000u + (16000u * t->tap + (c->taps - 1u) / 2u) / (c->taps - 1u);
}

uint16_t loop_duty(const config_t *c, uint32_t ua)
{
    int32_t num = ((int32_t)ua - 4000) * ((int32_t)c->duty20 - c->duty4);         /* |18000| * 47000 < 2^31 */
    int32_t d = c->duty4 + (num >= 0 ? num + 8000 : num - 8000) / 16000;
    return (uint16_t)(d < 0 ? 0 : d > 65535 ? 65535 : d);
}

uint16_t crc16(const uint8_t *p, uint32_t n)
{
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++) c = (uint16_t)((c & 1) ? (c >> 1) ^ 0xA001 : c >> 1);
    }
    return c;
}

/* days since 1970 of a civil date (proleptic Gregorian) */
static uint32_t days(uint32_t y, uint32_t m, uint32_t d)
{
    if (m <= 2) { y--; m += 12; }
    return 365u * y + y / 4 - y / 100 + y / 400 + (153u * (m - 3) + 2) / 5 + d - 1 - 719468u;
}

uint32_t cal_to_unix(const caltime_t *c)
{
    return days(2000u + c->yy, c->mo, c->dd) * 86400u + c->hh * 3600u + c->mi * 60u + c->ss;
}

void unix_to_cal(uint32_t t, caltime_t *c)
{
    uint32_t d = t / 86400u, s = t % 86400u, y = 1970u + d / 366u;
    while (days(y + 1, 1, 1) <= d) y++;
    uint32_t m = 1;
    while (m < 12 && days(y, m + 1, 1) <= d) m++;
    c->yy = (uint8_t)(y - 2000u);
    c->mo = (uint8_t)m;
    c->dd = (uint8_t)(d - days(y, m, 1) + 1);
    c->wd = (uint8_t)((d + 3) % 7 + 1);                     /* 1970-01-01 was a Thursday */
    c->hh = (uint8_t)(s / 3600u);
    c->mi = (uint8_t)(s / 60u % 60u);
    c->ss = (uint8_t)(s % 60u);
}
