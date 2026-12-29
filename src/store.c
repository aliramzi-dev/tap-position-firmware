/* Settings (two copies) and event ring in the 32 KB EEPROM. A power cut at any byte loses at most the write in progress. */
#include "app.h"
#include <string.h>

#define CFG_A        0x000u
#define CFG_B        0x100u
#define CFG_MAGIC    0x5450u      /* "TP" */
#define CFG_VERSION  3u

typedef struct { uint16_t magic, version; uint32_t seq; config_t cfg; uint16_t crc; } cfg_rec_t;
_Static_assert(sizeof(cfg_rec_t) <= 0x100, "settings copy must fit its area");

static bool write_span(uint32_t a, const uint8_t *b, uint32_t n)
{
    while (n) {
        uint32_t k = EE_PAGE - a % EE_PAGE;
        if (k > n) k = n;
        if (!ee_write(a, b, k)) return false;
        a += k; b += k; n -= k;
    }
    return true;
}

static bool read_cfg(uint32_t a, cfg_rec_t *r, bool *bus)
{
    if (!ee_read(a, (uint8_t *)r, sizeof *r)) { *bus = false; return false; }
    return r->magic == CFG_MAGIC && r->version == CFG_VERSION && crc16((const uint8_t *)r, offsetof(cfg_rec_t, crc)) == r->crc && config_valid(&r->cfg);
}

static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static uint32_t get32(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

/* 0 seq, 4 time, 8 ops, 12 type, 13 flags (bit 0 = time valid), 14 from, 16 to, 18..29 zero, 30 crc */
static void pack(const event_t *e, uint8_t *b)
{
    memset(b, 0, LOG_REC);
    put32(b, e->seq);
    put32(b + 4, e->time);
    put32(b + 8, e->ops);
    b[12] = e->type;
    b[13] = e->time_ok;
    put32(b + 14, (uint16_t)e->from | (uint32_t)(uint16_t)e->to << 16);
    uint16_t c = crc16(b, LOG_REC - 2);
    b[LOG_REC - 2] = (uint8_t)c;
    b[LOG_REC - 1] = (uint8_t)(c >> 8);
}

static bool unpack(const uint8_t *b, event_t *e)
{
    if (crc16(b, LOG_REC - 2) != (b[LOG_REC - 2] | b[LOG_REC - 1] << 8)) return false;
    uint32_t w = get32(b + 14);
    e->seq = get32(b);
    e->time = get32(b + 4);
    e->ops = get32(b + 8);
    e->type = b[12];
    e->time_ok = b[13] & 1;
    e->from = (int16_t)(uint16_t)w;
    e->to = (int16_t)(uint16_t)(w >> 16);
    return e->type != 0 && e->seq != 0xFFFFFFFFu;
}

static uint32_t slot(uint32_t seq) { return LOG_BASE + seq % LOG_SLOTS * LOG_REC; }

static bool write_cfg(uint32_t at, const cfg_rec_t *r)
{
    cfg_rec_t back;
    return write_span(at, (const uint8_t *)r, sizeof *r) && ee_read(at, (uint8_t *)&back, sizeof back) && !memcmp(r, &back, sizeof back);
}

bool store_load(store_t *s, config_t *c)
{
    cfg_rec_t a, b;
    bool bus = true;
    memset(s, 0, sizeof *s);
    config_default(c);
    bool va = read_cfg(CFG_A, &a, &bus), vb = read_cfg(CFG_B, &b, &bus);
    if (va && (!vb || (int32_t)(a.seq - b.seq) > 0)) { *c = a.cfg; s->cfg_seq = a.seq; s->cfg_ok = true; }
    else if (vb) { *c = b.cfg; s->cfg_seq = b.seq; s->cfg_ok = true; }

    bool any = false;
    uint32_t tap_seq = 0;
    for (uint32_t i = 0; i < LOG_SLOTS && bus; i += EE_PAGE / LOG_REC) {      /* one page at a time */
        uint8_t buf[64];
        bus = ee_read(LOG_BASE + i * LOG_REC, buf, sizeof buf);
        ee_idle();
        for (uint32_t k = 0; k < EE_PAGE / LOG_REC && bus; k++) {
            event_t e;
            if (!unpack(buf + k * LOG_REC, &e) || slot(e.seq) != LOG_BASE + (i + k) * LOG_REC) continue;
            s->count++;
            if (!any || e.seq >= s->next_seq) { s->next_seq = e.seq + 1; s->ops = e.ops; any = true; }
            if ((e.type == EV_TAP || e.type == EV_BOOT || e.type == EV_BASE) && (!s->have_last || e.seq >= tap_seq)) { s->have_last = true; s->last_tap = e.to; tap_seq = e.seq; }
        }
    }
    /* both copies always hold the newest settings, so one damaged copy can never bring back an older tap range */
    if (bus && s->cfg_ok && !(va && vb && a.seq == b.seq)) bus = s->cfg_seq == a.seq && va ? write_cfg(CFG_B, &a) : write_cfg(CFG_A, &b);
    s->ok = bus;
    return bus;
}

bool store_config(store_t *s, const config_t *c)
{
    cfg_rec_t r;
    memset(&r, 0, sizeof r);
    r.magic = CFG_MAGIC;
    r.version = CFG_VERSION;
    r.seq = s->cfg_seq + 1;
    r.cfg = *c;
    r.crc = crc16((const uint8_t *)&r, offsetof(cfg_rec_t, crc));
    if (!write_cfg(CFG_A, &r) || !write_cfg(CFG_B, &r)) { s->ok = false; return false; }      /* B is touched only after A is verified */
    s->cfg_seq = r.seq;
    s->cfg_ok = true;
    return true;
}

bool store_event(store_t *s, event_t *e)
{
    uint8_t b[LOG_REC];
    e->seq = s->next_seq;
    pack(e, b);
    uint8_t r[LOG_REC];
    if (!ee_write(slot(e->seq), b, sizeof b) || !ee_read(slot(e->seq), r, sizeof r) || memcmp(b, r, sizeof b)) { s->ok = false; return false; }
    s->next_seq++;
    s->ops = e->ops;
    if (s->count < LOG_SLOTS) s->count++;
    return true;
}

bool store_get(const store_t *s, uint32_t back, event_t *e)
{
    uint8_t b[LOG_REC];
    if (back >= s->count || back >= s->next_seq) return false;
    uint32_t q = s->next_seq - 1 - back;
    return ee_read(slot(q), b, sizeof b) && unpack(b, e) && e->seq == q;
}
