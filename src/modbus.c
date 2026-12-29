/* Modbus RTU slave: functions 03, 04, 06, 16. */
#include "app.h"

static uint32_t finish(uint8_t *b, uint32_t n)
{
    uint16_t c = crc16(b, n);
    b[n] = (uint8_t)c;
    b[n + 1] = (uint8_t)(c >> 8);
    return n + 2;
}

static uint32_t except(uint8_t *b, uint8_t code)
{
    b[1] |= 0x80;
    b[2] = code;
    return finish(b, 3);
}

uint32_t modbus_handle(const mb_map_t *m, uint8_t address, uint8_t *b, uint32_t len, uint32_t max)
{
    if (len < 4 || len > max || crc16(b, len - 2) != (b[len - 2] | b[len - 1] << 8)) return 0;
    bool all = b[0] == 0;                                   /* broadcast: act, never answer */
    if (b[0] != address && !all) return 0;
    uint8_t fc = b[1];
    uint32_t n = 0;
    if (fc == 3 || fc == 4) {
        if (all) return 0;
        if (len != 8) return except(b, 3);
        uint16_t reg = (uint16_t)(b[2] << 8 | b[3]), cnt = (uint16_t)(b[4] << 8 | b[5]);
        if (cnt < 1 || cnt > 125 || 5u + 2u * cnt > max) return except(b, 3);
        for (uint32_t i = 0; i < cnt; i++) {
            uint16_t v;
            if (reg + i > 0xFFFF || !(fc == 4 ? m->read_input : m->read_hold)((uint16_t)(reg + i), &v)) return except(b, 2);
            b[3 + 2 * i] = (uint8_t)(v >> 8);
            b[4 + 2 * i] = (uint8_t)v;
        }
        b[2] = (uint8_t)(2 * cnt);
        n = finish(b, 3u + 2u * cnt);
    } else if (fc == 6) {
        if (len != 8) return all ? 0 : except(b, 3);
        uint16_t reg = (uint16_t)(b[2] << 8 | b[3]), v = (uint16_t)(b[4] << 8 | b[5]);
        uint8_t e = m->write_hold(reg, v, false);
        if (!e) e = m->write_hold(reg, v, true);
        n = e ? except(b, e) : finish(b, 6);
    } else if (fc == 16) {
        uint16_t reg = (uint16_t)(b[2] << 8 | b[3]), cnt = len >= 9 ? (uint16_t)(b[4] << 8 | b[5]) : 0;
        if (cnt < 1 || cnt > 123 || len != 9u + 2u * cnt || b[6] != 2 * cnt || !m->write_range(reg, cnt)) return all ? 0 : except(b, 3);
        uint8_t e = 0;
        for (int pass = 0; pass < 2 && !e; pass++)          /* check everything before changing anything */
            for (uint32_t i = 0; i < cnt && !e; i++)
                e = reg + i > 0xFFFF ? 2 : m->write_hold((uint16_t)(reg + i), (uint16_t)(b[7 + 2 * i] << 8 | b[8 + 2 * i]), pass == 1);
        n = e ? except(b, e) : finish(b, 6);
    } else n = except(b, 1);
    return all ? 0 : n;
}
