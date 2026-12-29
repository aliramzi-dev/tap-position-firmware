/* PC tests of the firmware logic against an electrical model of the tap chain, the EEPROM and a Modbus master.
   gcc -O2 -Wall -Wextra -Isrc test/test_logic.c src/tap.c src/logic.c src/store.c src/modbus.c src/ui.c -lm -o t && ./t */
#include "app.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static long checks, fails;
static const char *part;
#define CHECK(x, ...) do { checks++; if (!(x)) { fails++; if (fails < 25) { printf("FAIL [%s] %s:%d %s  ", part, __FILE__, __LINE__, #x); printf(__VA_ARGS__); puts(""); } } } while (0)

/* ------------------------------------------------------------ electrical model of J2, R19-R26, D17, Q1 */
typedef struct { int n; double r[MAX_TAPS]; double cable; double tap; bool hi, com, lo; double vf; int com_to; } plant_t;   /* com_to 1 = COM shorted to ground, 2 = to 3.3 V */
                                                                                                                                       /* tap -1 = wiper in the air */
static double noise_mv = 1.0;
static double rnd(void) { return rand() / (double)RAND_MAX * 2 - 1; }
static double com_hold;

static void volts(const plant_t *p, bool low, int bias, double *hi, double *com, double *lo)
{
    double rc = 0, below = 0, rret = low ? 1 / (1 / 100.05 + 1 / 4700.0) : 4700;
    for (int i = 0; i < p->n - 1; i++) { rc += p->r[i]; if (i < p->tap) below += p->r[i] * fmin(1, p->tap - i); }
    bool loop = p->hi && p->lo;
    double vs = 3.3 - p->vf, i = loop ? vs / (100 + 2 * p->cable + rc + rret) : 0;
    *lo = loop ? i * rret : 0;
    *hi = loop ? vs - i * 100 : vs + p->vf * .4;                        /* diode drop nearly vanishes without current */
    if (p->com_to) {                                                    /* the short also loads the chain through the wiper */
        double v = p->com_to == 1 ? 0 : 3.3;
        *com = com_hold = bias < 0 ? v : (v * 100000 + (bias ? 3.3 : 0) * 10000) / 110000;
        if (p->tap < 0) return;
        double up = p->cable + rc - below;
        if (p->lo) *lo = v * rret / (rret + p->cable + below);
        if (p->hi) *hi = v > vs ? v : vs - (vs - v) * 100 / (100 + up);     /* D17 blocks when fed backwards */
        return;
    }
    bool com_ok = p->com && p->tap >= 0 && (p->hi || p->lo);
    double vw, rth;
    if (com_ok) {
        double a = 100 + p->cable + rc - below, b = rret + p->cable + below;
        if (loop) { vw = *lo + i * (p->cable + below); rth = a * b / (a + b); }
        else if (p->hi) { vw = *hi; rth = a; }
        else { vw = 0; rth = b; }
        rth += 10000;
        *com = bias < 0 ? vw : (vw * 100000 + (bias ? 3.3 : 0) * rth) / (100000 + rth);
        com_hold = *com;
    } else if (bias < 0) *com = com_hold;                               /* capacitor keeps the last voltage */
    else *com = com_hold = bias ? 3.28 : .02;
}

static uint16_t counts(double v)
{
    double c = (v + rnd() * noise_mv / 1000) / 3.3 * ADC_FULL;
    return (uint16_t)(c < 0 ? 0 : c > ADC_FULL ? ADC_FULL : c);
}

/* same sequence and timing as measure_poll() in main.c */
static uint32_t clk;
static uint32_t last_diag;
static bool q1 = true;
static void run(tap_t *t, config_t *c, const plant_t *p, uint32_t dur, void (*each)(tap_t *))
{
    double h, m, l;
    for (uint32_t end = clk + dur; (int32_t)(end - clk) > 0;) {
        if (q1 != t->low_range) { q1 = t->low_range; clk += 25; }
        volts(p, q1, -1, &h, &m, &l);
        frame_t f = {counts(h), counts(m), counts(l)};
        clk += 10;
        tap_sample(t, c, &f, q1, clk);
        if (each) each(t);
        if (clk - last_diag >= 2000 || (t->want_diag && clk - last_diag >= 250)) {
            clk += 30; volts(p, false, -1, &h, &m, &l); frame_t d = {counts(h), counts(m), counts(l)};
            clk += 70; volts(p, false, 1, &h, &m, &l); uint16_t ch = counts(m);
            clk += 63; volts(p, false, 0, &h, &m, &l); uint16_t cl = counts(m);
            tap_diagnose(t, c, &d, ch, cl, clk);
            clk += 60;
            last_diag = clk;
        }
    }
}

static plant_t chain(int n, double step, double cable)
{
    plant_t p = {.n = n, .cable = cable, .hi = true, .com = true, .lo = true, .vf = .62};
    for (int i = 0; i < n - 1; i++) p.r[i] = step * (1 + .01 * rnd());
    return p;
}
static void fresh(tap_t *t, config_t *c, int n) { config_default(c); c->taps = (uint8_t)n; tap_init(t, 0); q1 = true; com_hold = 0; }

static int expect_tap;
static void never_wrong(tap_t *t) { if (t->valid) CHECK(t->tap == expect_tap, "shows %d, real %d", t->tap, expect_tap); }

static void no_fault(tap_t *t) { CHECK(t->valid && !t->fault, "fault %d in a normal change", t->fault); }

static void test_positions(void)
{
    part = "positions";
    static const double S[] = {10, 22, 47, 100, 330, 1000};
    for (int n = 2; n <= MAX_TAPS; n++)
        for (int s = 0; s < 6; s++)
            for (int rev = 0; rev < 2; rev++) {
                plant_t p = chain(n, S[s], S[s] * .15);
                for (int k = 0; k < n; k += (n > 12 && s % 2 ? 3 : 1)) {
                    tap_t t; config_t c;
                    fresh(&t, &c, n);
                    c.reverse = (uint8_t)rev;
                    p.tap = k;
                    p.vf = .45 + .25 * rand() / RAND_MAX;
                    expect_tap = rev ? n - 1 - k : k;
                    run(&t, &c, &p, 2500, never_wrong);
                    CHECK(t.valid && t.tap == expect_tap, "n=%d step=%g tap=%d got %d valid %d fault %d", n, S[s], k, t.tap, t.valid, t.fault);
                    double r = S[s] * (n - 1) * 1.0;
                    CHECK(fabs(t.chain_ohm - r) < r * .08 + S[s] * .4 + 2, "chain %u want %g", (unsigned)t.chain_ohm, r);
                }
            }
}

static void test_open_wires(void)
{
    part = "open wires";
    static const double S[] = {10, 100, 1000};
    for (int s = 0; s < 3; s++)
        for (int n = 3; n <= 35; n += 8)
            for (int w = 0; w < 3; w++)
                for (int k = 0; k < n; k++) {
                    plant_t p = chain(n, S[s], S[s] * .1);
                    tap_t t; config_t c;
                    fresh(&t, &c, n);
                    expect_tap = k;
                    p.tap = k;
                    run(&t, &c, &p, 2500, never_wrong);
                    CHECK(t.valid, "start n=%d k=%d", n, k);
                    *(w == 0 ? &p.hi : w == 1 ? &p.com : &p.lo) = false;
                    run(&t, &c, &p, 9000, never_wrong);                     /* a wrong tap must never be confirmed */
                    int want = w == 0 ? F_HI_OPEN : w == 1 ? F_COM_OPEN : F_LO_OPEN;
                    CHECK(!t.valid && t.fault == want, "n=%d step=%g tap=%d wire %d fault %d", n, S[s], k, w, t.fault);
                    CHECK(t.ops == 0, "ops %u", (unsigned)t.ops);
                    p.hi = p.com = p.lo = true;
                    run(&t, &c, &p, 4000, never_wrong);
                    CHECK(t.valid && t.tap == k && t.fault == F_NONE, "repair n=%d tap=%d fault %d", n, k, t.fault);
                    /* power-up with the wire already open */
                    *(w == 0 ? &p.hi : w == 1 ? &p.com : &p.lo) = false;
                    fresh(&t, &c, n);
                    run(&t, &c, &p, 9000, never_wrong);
                    CHECK(t.fault == want && !t.have_tap, "cold n=%d tap=%d wire %d fault %d", n, k, w, t.fault);
                }
    plant_t p = chain(19, 100, 0);
    tap_t t; config_t c;
    fresh(&t, &c, 19);
    p.tap = 4;
    memset(p.r, 0, sizeof p.r);
    run(&t, &c, &p, 5000, NULL);
    CHECK(t.fault == F_SHORT && !t.valid, "short: %d", t.fault);
}

static int changes, seen[64];
static void count(tap_t *t) { if (t->changed) { if (changes < 64) seen[changes] = t->tap; changes++; } }

static void test_changes(void)
{
    part = "tap changes";
    for (int mode = 0; mode < 3; mode++) {                                  /* break-before-make, make-before-break, bouncing */
        plant_t p = chain(19, 100, 5);
        tap_t t; config_t c;
        fresh(&t, &c, 19);
        p.tap = 0;
        run(&t, &c, &p, 3000, NULL);
        changes = 0;
        for (int k = 1; k < 19; k++) {
            if (mode == 0) { p.tap = -1; run(&t, &c, &p, 1500, count); }
            if (mode == 1) { p.tap = k - .5; double a = p.r[k - 1]; p.r[k - 1] = 0; run(&t, &c, &p, 300, count); p.r[k - 1] = a; }
            if (mode == 2) for (int b = 0; b < 12; b++) { p.tap = b & 1 ? k : -1; run(&t, &c, &p, 20 + rand() % 60, count); }
            p.tap = k;
            run(&t, &c, &p, 2500, count);
            CHECK(t.valid && t.tap == k, "mode %d at %d shows %d fault %d", mode, k, t.tap, t.fault);
        }
        CHECK(changes == 18 && t.ops == 18, "mode %d counted %d", mode, changes);
        for (int k = 0; k < 18; k++) CHECK(seen[k] == k + 1, "order %d %d", k, seen[k]);
    }
    plant_t p = chain(19, 100, 5);                                           /* wiper stops half way */
    tap_t t; config_t c;
    fresh(&t, &c, 19);
    p.tap = 5;
    run(&t, &c, &p, 3000, NULL);
    p.r[18] = 0;
    for (int i = 17; i > 5; i--) p.r[i + 1] = p.r[i];
    p.n = 20; p.r[5] = 50; p.r[6] = 50; p.tap = 6;                            /* contact in the middle of step 5-6 */
    uint32_t t0 = clk;
    run(&t, &c, &p, 8000, NULL);
    CHECK(t.fault == F_NONE && t.valid && t.tap == 5, "still within time: %d valid %d tap %d ratio %u after %u ms", t.fault, t.valid, t.tap, t.ratio, (unsigned)(clk - t0));
    run(&t, &c, &p, 5000, NULL);
    CHECK(t.fault == F_STUCK && !t.valid, "stuck: %d", t.fault);
    p.tap = 7;
    run(&t, &c, &p, 3000, NULL);
    CHECK(t.fault == F_NONE && t.tap == 6, "free again %d %d", t.fault, t.tap);
}

static void test_dangerous(void)                                            /* cases found by the review: never healthy on a wrong value */
{
    part = "dangerous";
    static const double S[] = {10, 100, 1000};
    for (int s = 0; s < 3; s++) for (int n = 2; n <= 35; n += 3) for (int to = 1; to <= 2; to++) for (int k = 0; k < n; k += 1 + n / 6) {
        plant_t p = chain(n, S[s], S[s] * .1);
        tap_t t; config_t c;
        fresh(&t, &c, n);
        p.tap = k; expect_tap = k;
        run(&t, &c, &p, 2500, never_wrong);
        p.com_to = to;
        run(&t, &c, &p, 4000, never_wrong);
        CHECK(!t.valid && t.fault, "n=%d step=%g tap=%d short %d fault %d", n, S[s], k, to, t.fault);
        p.com_to = 0;
        run(&t, &c, &p, 3000, never_wrong);
        CHECK(t.valid && t.tap == k && !t.fault && !t.ops, "recovered %d", t.fault);
        p.com_to = to; fresh(&t, &c, n);
        run(&t, &c, &p, 4000, never_wrong);
        CHECK(!t.have_tap && t.fault, "cold short %d", t.fault);
        p.tap = -1; fresh(&t, &c, n); run(&t, &c, &p, 4000, never_wrong);
        CHECK(!t.have_tap && t.fault == F_COM_SHORT, "short with the wiper in the air %d", t.fault);
    }
    plant_t p = chain(19, 100, 5); tap_t t; config_t c;                       /* contact chatters between two taps and never settles */
    fresh(&t, &c, 19);
    p.tap = 5; run(&t, &c, &p, 3000, NULL);
    for (int i = 0; i < 70; i++) { p.tap = 5 + (i & 1); run(&t, &c, &p, 200, NULL); CHECK(i < 2 || t.moving || !t.valid, "chatter shown as steady at %d", i); }
    CHECK(t.fault == F_STUCK && !t.valid, "chatter fault %d", t.fault);
    p.tap = 6; run(&t, &c, &p, 2500, NULL); CHECK(t.valid && !t.moving && t.tap == 6 && t.ops == 1, "settled %d", t.tap);

    fresh(&t, &c, 19); c.stuck_s = 2;                                        /* open COM must be reported as such even with the shortest stuck time */
    p.tap = 5; run(&t, &c, &p, 3000, NULL);
    p.com = false; run(&t, &c, &p, 9000, NULL); CHECK(t.fault == F_COM_OPEN, "open COM reported as %d", t.fault);
    p.com = true;

    fresh(&t, &c, 19); p.tap = 5; run(&t, &c, &p, 3000, NULL);                /* long travel, then one short-like sample */
    p.tap = -1; run(&t, &c, &p, 3500, NULL);
    frame_t f = {30000, 29950, 29900}; tap_sample(&t, &c, &f, true, clk += 10); CHECK(t.fault != F_SHORT, "one sample is not a short");

    fresh(&t, &c, 19); p.tap = 18; run(&t, &c, &p, 3000, NULL); CHECK(t.tap == 18, "19");       /* fewer taps configured while running */
    c.taps = 10; CHECK(loop_target_ua(&c, &t, false) == 2000, "index beyond the range drives %u", (unsigned)loop_target_ua(&c, &t, false));
    uint32_t ops = t.ops; tap_remap(&t); CHECK(!t.valid && !t.have_tap && t.ops == ops, "remap");
    run(&t, &c, &p, 3000, NULL); CHECK(t.valid && t.tap == 9 && t.ops == ops && !t.changed, "new meaning without counting an operation: %d", t.tap);
    tap_lost(&t); CHECK(!t.valid && t.fault == F_NO_SIGNAL, "converter failure"); run(&t, &c, &p, 2500, NULL); CHECK(t.valid && !t.fault, "back");
    for (int i = 0; i < 60; i++) {                                            /* symptoms alternate between HI and LO: the old value must not be held for ever */
        p.hi = i & 1; p.lo = !p.hi; run(&t, &c, &p, 900, NULL); }
    CHECK(!t.valid && t.fault, "alternating open wires hold the old value"); p.hi = p.lo = true; run(&t, &c, &p, 4000, NULL); CHECK(t.valid && !t.fault, "repaired %d", t.fault);
    {   frame_t d = {50000, 30000, 100}; d.lo = 0;                           /* one failed wire check takes the proof away: no tap without a new check */
        tap_diagnose(&t, &c, &d, 0, 0, clk); CHECK(t.moving, "failed check ignored");
        double h, m, l; volts(&p, t.low_range, -1, &h, &m, &l); frame_t g = {counts(h), counts(m), counts(l)};
        for (int i = 0; i < 200; i++) { tap_sample(&t, &c, &g, t.low_range, clk += 10); CHECK(t.moving || !t.valid, "old proof reused after %d ms", i * 10); }
        run(&t, &c, &p, 4000, NULL); CHECK(t.valid && !t.moving, "proven again"); }
    c.settle_ms = 5000; c.stuck_s = 2;                                       /* legal but contradictory: a normal change must still pass */
    p.tap = 4; run(&t, &c, &p, 9000, no_fault); CHECK(t.valid && !t.fault && t.tap == 2, "long settling time: fault %d tap %d", t.fault, t.tap);
    p.tap = 18; run(&t, &c, &p, 9000, NULL); CHECK(t.valid && t.tap == 9, "back %d", t.tap); config_default(&c); c.taps = 10;
    clk = 0xFFFFE000u; last_diag = clk; run(&t, &c, &p, 20000, NULL); CHECK(t.valid && !t.fault && t.tap == 9, "49.7 day tick wrap: fault %d", t.fault);
}

static int learn_poll(tap_t *t, config_t *c) { return learn_accept(t, c); }      /* operator confirms at once */

static void test_learning(void)
{
    part = "learning";
    for (int trial = 0; trial < 40; trial++) {
        int n = 5 + rand() % 31;
        plant_t p = chain(n, 10, 10);                                        /* long cable: as much resistance as a step */
        for (int i = 0; i < n - 1; i++) p.r[i] = 10 * (.75 + .5 * rand() / RAND_MAX);      /* unequal steps */
        tap_t t; config_t c;
        fresh(&t, &c, n);
        bool down = trial & 1;
        p.tap = down ? n - 1 : 0;
        run(&t, &c, &p, 1000, NULL);
        learn_start(&t);
        int r = 0;
        for (int k = 0; k < n; k++) {
            if (k) { p.tap = -1; run(&t, &c, &p, 700, NULL); }
            p.tap = down ? n - 1 - k : k;
            run(&t, &c, &p, 3500, NULL);
            CHECK(t.learn_n == k + 1, "n=%d recorded %d at %d", n, t.learn_n, k + 1);
            r = learn_poll(&t, &c);
        }
        CHECK(r == 1 && c.table_ok && config_valid(&c), "n=%d result %d", n, r);
        for (int k = 0; k < n; k++) {
            p.tap = down ? n - 1 - k : k;
            expect_tap = k;
            tap_init(&t, 0);
            run(&t, &c, &p, 2500, never_wrong);
            CHECK(t.valid && t.tap == k, "n=%d learned tap %d shows %d", n, k, t.tap);
        }
    }
    plant_t p = chain(5, 100, 0); tap_t t; config_t c;                        /* operator goes back: table refused */
    fresh(&t, &c, 5);
    learn_start(&t);
    static const int W[] = {0, 1, 2, 1, 2};
    int r = 0;
    for (int k = 0; k < 5; k++) { p.tap = W[k]; run(&t, &c, &p, 3500, NULL); r = learn_poll(&t, &c); }
    CHECK(!r && t.learning && !c.table_ok, "went back: %d", r);
    p = chain(5, 100, 0); fresh(&t, &c, 3); learn_start(&t); r = 0;           /* stops early: far end never seen */
    for (int k = 0; k < 3; k++) { p.tap = k; run(&t, &c, &p, 3500, NULL); r = learn_poll(&t, &c); }
    CHECK(!r && !c.table_ok, "incomplete run accepted: %d", r);
    static const double X[] = {0, 1, 1.5, 2, 3, 4};                           /* one extra stop between two taps */
    p = chain(5, 100, 0); fresh(&t, &c, 5); learn_start(&t);
    for (int k = 0; k < 6; k++) { p.tap = X[k]; run(&t, &c, &p, 3500, NULL); r = learn_ready(&t, &c); CHECK(k == 5 ? !r : 1, "extra contact accepted"); }
    CHECK(t.learn_n == 6, "extra contact not noticed, %d", t.learn_n);
    p.tap = 3; run(&t, &c, &p, 3500, NULL); CHECK(!learn_ready(&t, &c), "accepted after going back to the fifth of six contacts");
    static const double Y[] = {0, 1, 1.5, 2, 3.76, 4};                        /* extra stop, then a last step too small to be one */
    for (int rev = 0; rev < 2; rev++) {
        fresh(&t, &c, 5); learn_start(&t);
        for (int k = 0; k < 6; k++) { p.tap = rev ? 4 - Y[k] : Y[k]; run(&t, &c, &p, 3500, NULL); }
        CHECK(!learn_ready(&t, &c) && !learn_accept(&t, &c) && !c.table_ok, "ambiguous last stop accepted, rev %d", rev);
    }
    static const double V[] = {0, 1, 1.5, 2, 3.76, 3.52, 3.88, 4};            /* two short transients move the dwell reference between 3.76 and 4 */
    fresh(&t, &c, 5); learn_start(&t);
    for (int k = 0; k < 8; k++) { p.tap = V[k]; run(&t, &c, &p, k == 5 || k == 6 ? 100 : 3500, NULL); }
    CHECK(!learn_ready(&t, &c), "end hidden by transients accepted");
    static const double Z[] = {0, .24, 1, 3, 4};                              /* right number of stops, but one step is far too small */
    fresh(&t, &c, 5); learn_start(&t);
    for (int k = 0; k < 5; k++) { p.tap = Z[k]; run(&t, &c, &p, 3500, NULL); }
    CHECK(!learn_ready(&t, &c), "tiny step accepted");
    p.tap = 0; fresh(&t, &c, 5); run(&t, &c, &p, 3000, NULL); learn_start(&t);
    for (int k = 0; k < 5; k++) { p.tap = k; run(&t, &c, &p, 3500, NULL); }
    CHECK(learn_ready(&t, &c), "complete"); p.tap = -1; run(&t, &c, &p, 3000, NULL); CHECK(!learn_ready(&t, &c), "confirmed while the changer moves");
    p.tap = 3; run(&t, &c, &p, 3500, NULL); CHECK(!learn_ready(&t, &c), "confirmed away from the last tap");
    t.learning = false; CHECK(!t.valid, "cancelled"); run(&t, &c, &p, 3000, NULL); CHECK(t.valid && t.tap == 3 && !c.table_ok, "old map confirmed afresh");
}

static void test_loop(void)
{
    part = "4-20 mA";
    config_t c; tap_t t;
    config_default(&c);
    memset(&t, 0, sizeof t);
    t.valid = t.have_tap = true;
    double worst = 0;
    for (int n = 2; n <= MAX_TAPS; n++)
        for (int k = 0; k < n; k++)
            for (int u = 0; u < 12; u++) {
                /* hardware: reference +-0.2 %, sense +-0.2 %, divider, 1.5 mV offset; calibrated by the key procedure in 4-count steps */
                double full = 25000 * .990779 * (1 + .004 * rnd()), off = 15 * rnd();
                c.duty4 = (uint16_t)(DUTY4_NOM + 4 * lround(((4000 - off) * 65536 / full - DUTY4_NOM) / 4));
                c.duty20 = (uint16_t)(DUTY20_NOM + 4 * lround(((20000 - off) * 65536 / full - DUTY20_NOM) / 4));
                CHECK(config_valid(&c), "cal range %u %u", c.duty4, c.duty20);
                c.taps = (uint8_t)n;
                t.tap = (uint8_t)k;
                double ideal = 4000 + 16000.0 * k / (n - 1);
                double real = loop_duty(&c, loop_target_ua(&c, &t, false)) * full / 65536 + off;
                if (fabs(real - ideal) > worst) worst = fabs(real - ideal);
                CHECK(fabs(real - ideal) < 4, "n=%d k=%d %g uA want %g", n, k, real, ideal);
                for (int f = 2000; f <= 22000; f += 20000) { double x = loop_duty(&c, (uint32_t)f) * full / 65536 + off; CHECK(fabs(x - f) < 4, "fault level %g", x); }
            }
    printf("    worst calibrated arithmetic error %.2f uA (limit 40)\n", worst);
    config_default(&c);
    c.taps = 19;
    t.tap = 9;
    CHECK(loop_target_ua(&c, &t, false) == 12000, "tap 10 of 19");
    CHECK(loop_target_ua(&c, &t, true) == 2000, "low fault");
    c.fault_mode = FAULT_HIGH_22MA; CHECK(loop_target_ua(&c, &t, true) == 22000, "high fault");
    c.fault_mode = FAULT_HOLD; CHECK(loop_target_ua(&c, &t, true) == 12000, "hold");
    t.have_tap = t.valid = false; CHECK(loop_target_ua(&c, &t, false) == 2000, "never measured");
}

/* ------------------------------------------------------------ EEPROM with power cut after a given number of bytes */
static uint8_t mem[EE_SIZE];
static long budget = -1;
static bool dead;
bool ee_read(uint32_t a, uint8_t *b, uint32_t n) { if (dead || a + n > EE_SIZE) return false; memcpy(b, mem + a, n); return true; }
bool ee_write(uint32_t a, const uint8_t *b, uint32_t n)
{
    CHECK(n && n <= EE_PAGE && a / EE_PAGE == (a + n - 1) / EE_PAGE && a + n <= EE_SIZE, "page crossing at %u+%u", (unsigned)a, (unsigned)n);
    for (uint32_t i = 0; i < n; i++) {
        if (dead) return false;
        if (budget == 0) { dead = true; mem[a + i] = (uint8_t)rand(); return false; }      /* byte in progress is garbage */
        if (budget > 0) budget--;
        mem[a + i] = b[i];
    }
    return !dead;
}
void ee_idle(void) {}

static void test_store(void)
{
    part = "EEPROM";
    memset(mem, 0xFF, sizeof mem);
    store_t s; config_t c, d;
    CHECK(store_load(&s, &c) && s.count == 0 && s.next_seq == 0 && c.taps == 19, "blank device");
    for (uint32_t i = 0; i < LOG_SLOTS * 2 + 77; i++) {
        event_t e = {0, 1000 + i, i, EV_TAP, (int16_t)(i % 19), (int16_t)((i + 1) % 19), i & 1};
        CHECK(store_event(&s, &e) && e.seq == i, "event %u", (unsigned)i);
    }
    uint32_t total = LOG_SLOTS * 2 + 77;
    store_t r;
    CHECK(store_load(&r, &c) && r.next_seq == total && r.count == LOG_SLOTS && r.ops == total - 1, "reload %u %u", (unsigned)r.next_seq, (unsigned)r.count);
    event_t e;
    { event_t big = {0, 7, 0x1234567, EV_TAP, 133, -99, true}; store_t k = r; CHECK(store_event(&k, &big), "write"); CHECK(store_load(&r, &c) && r.ops == 0x1234567 && r.have_last && r.last_tap == -99, "32 bit counter %x last %d", (unsigned)r.ops, r.last_tap);
      CHECK(store_get(&r, 0, &e) && e.from == 133 && e.to == -99, "tap numbers %d %d", e.from, e.to); total++; }
    for (uint32_t b = 1; b < LOG_SLOTS; b += 13) CHECK(store_get(&r, b, &e) && e.seq == total - 1 - b && e.time == 1000 + e.seq && e.time_ok == (e.seq & 1), "get %u", (unsigned)b);
    CHECK(!store_get(&r, LOG_SLOTS, &e), "past the end");
    for (int cut = 0; cut <= (int)LOG_REC; cut++) {                             /* power cut inside an event */
        store_load(&s, &c);
        uint32_t q = s.next_seq;
        budget = cut; dead = false;
        event_t n = {0, 5, 4242, EV_TAP, 1, 2, true};
        (void)store_event(&s, &n);
        budget = -1; dead = false;
        CHECK(store_load(&r, &c) && (r.next_seq == q || r.next_seq == q + 1), "cut %d: %u -> %u", cut, (unsigned)q, (unsigned)r.next_seq);
        CHECK(r.count >= LOG_SLOTS - 1, "count %u", (unsigned)r.count);
    }
    memset(mem, 0xFF, 0x400);
    store_load(&s, &c);
    for (int round = 0; round < 6; round++)
        for (int cut = 0; cut < 110; cut++) {                                /* power cut inside a settings save: old or new, never garbage */
            store_load(&s, &c);
            d = c;
            d.address = (uint8_t)(1 + rand() % 247);
            d.settle_ms = (uint16_t)(100 + rand() % 4900);
            budget = cut; dead = false;
            bool ok = store_config(&s, &d);
            budget = -1; dead = false;
            config_t g;
            store_load(&r, &g);
            CHECK(!memcmp(&g, &d, sizeof g) || (!ok && !memcmp(&g, &c, sizeof g)), "cut %d ok %d", cut, ok);
        }
    dead = true;
    CHECK(!store_load(&s, &c) && config_valid(&c) && !s.ok && !s.cfg_ok, "missing EEPROM gives defaults");
    dead = false;
    CHECK(store_load(&s, &c) && s.cfg_ok, "commissioned");
    for (int bad = 0; bad < 2; bad++) {                                       /* 19 taps saved, then 35, then either copy damaged: never 19 again */
        store_load(&s, &c); c.taps = 19; store_config(&s, &c); c.taps = 35; CHECK(store_config(&s, &c), "save");
        mem[bad * 0x100 + 20] ^= 1; CHECK(store_load(&s, &c) && s.cfg_ok && c.taps == 35, "copy %d damaged: %d taps", bad, c.taps);
        mem[(1 - bad) * 0x100 + 20] ^= 1; CHECK(store_load(&s, &c) && s.cfg_ok && c.taps == 35, "copy %d was not repaired", bad);
    }
    mem[20] ^= 1; mem[0x100 + 20] ^= 1;
    CHECK(store_load(&s, &c) && s.ok && !s.cfg_ok && c.taps == 19, "both copies damaged: not commissioned");
}

static uint16_t hold[8];
static bool ri(uint16_t r, uint16_t *v) { if (r > 9) return false; *v = (uint16_t)(0x100 + r); return true; }
static bool rh(uint16_t r, uint16_t *v) { if (r > 7) return false; *v = hold[r]; return true; }
static uint8_t wh(uint16_t r, uint16_t v, bool commit) { if (r > 7) return 2; if (v > 1000) return 3; if (commit) hold[r] = v; return 0; }
static bool wrg(uint16_t r, uint16_t n) { return n == 1 || r + n <= 12; }
static const mb_map_t M = {ri, rh, wrg, wh};
static uint32_t ask(uint8_t *b, int n, ...)
{
    (void)n;
    uint16_t c = crc16(b, (uint32_t)n);
    b[n] = (uint8_t)c; b[n + 1] = (uint8_t)(c >> 8);
    return modbus_handle(&M, 17, b, (uint32_t)n + 2, 256);
}

static void test_modbus(void)
{
    part = "Modbus";
    uint8_t v[] = {0x11, 0x03, 0x00, 0x6B, 0x00, 0x03};
    CHECK(crc16(v, 6) == 0x8776, "published CRC vector %04X", crc16(v, 6));
    uint8_t b[300] = {17, 4, 0, 2, 0, 3};
    uint32_t n = ask(b, 6);
    CHECK(n == 11 && b[2] == 6 && b[4] == 2 && b[8] == 4 && crc16(b, 11) == 0, "read input %u", (unsigned)n);
    uint8_t w[300] = {17, 6, 0, 5, 1, 0x2C};
    CHECK(ask(w, 6) == 8 && hold[5] == 300, "write single");
    uint8_t m[300] = {17, 16, 0, 1, 0, 2, 4, 0, 7, 0, 9};
    CHECK(ask(m, 11) == 8 && hold[1] == 7 && hold[2] == 9, "write multiple");
    uint8_t x[300] = {17, 16, 0, 1, 0, 2, 4, 0, 99, 0xFF, 0xFF};
    CHECK(ask(x, 11) == 5 && x[1] == 0x90 && x[2] == 3 && hold[1] == 7, "nothing written when one value is bad");
    uint8_t k[300] = {17, 16, 0, 11, 0, 2, 4, 0, 1, 0, 1}; CHECK(ask(k, 11) == 5 && k[2] == 3, "settings and clock in one request refused");
    uint8_t y[300] = {17, 4, 0, 9, 0, 2}; CHECK(ask(y, 6) == 5 && y[1] == 0x84 && y[2] == 2, "illegal address");
    uint8_t z[300] = {17, 4, 0, 0, 0, 126}; CHECK(ask(z, 6) == 5 && z[2] == 3, "too many");
    uint8_t f[300] = {17, 8, 0, 0, 0, 0}; CHECK(ask(f, 6) == 5 && f[1] == 0x88 && f[2] == 1, "illegal function");
    uint8_t g[300] = {18, 4, 0, 0, 0, 1}; CHECK(ask(g, 6) == 0, "other station");
    uint8_t h[300] = {0, 6, 0, 3, 0, 42}; CHECK(ask(h, 6) == 0 && hold[3] == 42, "broadcast acts silently");
    uint8_t q[300] = {17, 4, 0, 0, 0, 1, 1, 2}; CHECK(modbus_handle(&M, 17, q, 8, 256) == 0, "bad CRC ignored");
    for (int i = 0; i < 300000; i++) {                                       /* garbage, half of it with a valid CRC */
        uint8_t r[260];
        uint32_t len = (uint32_t)rand() % 257;
        for (uint32_t k = 0; k < len; k++) r[k] = (uint8_t)rand();
        if (len > 4 && i & 1) { r[0] = 17; r[1] = (uint8_t)(i & 2 ? 16 : rand() % 20); uint16_t c = crc16(r, len - 2); r[len - 2] = (uint8_t)c; r[len - 1] = (uint8_t)(c >> 8); }
        r[258] = 0xAA;
        uint32_t a = modbus_handle(&M, 17, r, len, 256);
        CHECK(a <= 256 && r[258] == 0xAA && (a == 0 || crc16(r, a) == 0), "fuzz len %u answer %u", (unsigned)len, (unsigned)a);
    }
}

static void test_time(void)
{
    part = "calendar";
    caltime_t c;
    unix_to_cal(1797724800u, &c);                                             /* 2026-12-20 00:00 UTC, a Sunday */
    CHECK(c.yy == 26 && c.mo == 12 && c.dd == 20 && c.wd == 7 && c.hh == 0, "%d-%d-%d wd %d", c.yy, c.mo, c.dd, c.wd);
    unix_to_cal(951782400u, &c); CHECK(c.yy == 0 && c.mo == 2 && c.dd == 29, "leap 2000");
    for (uint32_t t = 946684800u; t < 4102444800u - 40000u; t += 39119u) { unix_to_cal(t, &c); CHECK(cal_to_unix(&c) == t && c.mo >= 1 && c.mo <= 12 && c.dd <= 31, "round trip %u", (unsigned)t); }
}

/* ------------------------------------------------------------ panel */
static ui_t U; static config_t C; static uint32_t T; static uint8_t last_req;
static void key(uint8_t k, uint32_t hold_ms)
{
    last_req = 0;
    for (uint32_t i = 0; i < hold_ms; i += 5, T += 5) { uint8_t r = ui_keys(&U, &C, k, T); if (r) last_req = r; }
    for (uint32_t i = 0; i < 60; i += 5, T += 5) { uint8_t r = ui_keys(&U, &C, 0, T); if (r) last_req = r; }
}
static void test_panel(void)
{
    part = "panel";
    seg_t s;
    seg_number(&s, 19); CHECK(s.digit[0] == 0 && s.digit[1] == 0x06 && s.digit[2] == 0x6F, "19");
    seg_number(&s, -9); CHECK(s.digit[1] == 0x40 && s.digit[2] == 0x6F, "-9");
    seg_number(&s, 0); CHECK(s.digit[2] == 0x3F && s.digit[1] == 0, "0");
    ui_init(&U); config_default(&C); T = 1000;
    key(K_ENT, 1000); CHECK(U.state == 0, "short press does not open the menu");
    key(K_ENT, 3200); CHECK(U.state == 1 && U.item == 0, "menu after 3 s");
    key(K_ENT, 80); CHECK(U.state == 2 && U.value == 19, "edit taps %d", (int)U.value);
    key(K_DN, 80); key(K_DN, 80); CHECK(U.value == 17, "down");
    key(K_UP, 8000); CHECK(U.value == 35, "repeat stops at the limit %d", (int)U.value);
    key(K_ENT, 80); CHECK(U.state == 1 && C.taps == 19, "not active before saving");
    key(K_UP, 80); key(K_ENT, 80); for (int i = 0; i < 18; i++) key(K_DN, 60); key(K_ENT, 80);
    key(K_ENT, 1700); CHECK(last_req == UI_SAVE && C.taps == 35 && C.first == -17 && U.state == 0, "saved %d %d", C.taps, C.first);
    key(K_ENT, 3200); key(K_ENT, 80); key(K_UP, 80); key(K_ENT, 80); T += 61000; key(0, 100); CHECK(U.state == 0 && C.taps == 35, "menu times out without saving");
    key(K_ENT, 3200); for (int i = 0; i < 9; i++) key(K_UP, 60); key(K_ENT, 80);
    CHECK(ui_loop_duty(&U) == DUTY4_NOM, "4 mA forced while calibrating"); key(K_UP, 60); CHECK(ui_loop_duty(&U) == DUTY4_NOM + 4, "trim");
    key(K_ENT, 60); CHECK(ui_loop_duty(&U) == -1, "released"); key(K_ENT, 1700); CHECK(C.duty4 == DUTY4_NOM + 4, "cal saved");
    key(K_ENT, 3200); for (int i = 0; i < 4; i++) key(K_UP, 60); key(K_ENT, 80); key(K_UP, 80); key(K_ENT, 80);       /* address changed here ... */
    C.reverse = 1;                                                            /* ... while a Modbus master turns the direction */
    key(K_ENT, 1700); CHECK(C.reverse == 1 && C.address == 2, "remote change undone: rev %d addr %d", C.reverse, C.address);
    for (int i = 0; i < 400000; i++) { uint8_t r = ui_keys(&U, &C, (uint8_t)(rand() % 60 ? U.last_raw : rand() & 7), T += 5); (void)r; CHECK(config_valid(&C), "fuzz made bad settings"); if (U.state == 3 && rand() % 500 == 0) U.state = 0; }
    tap_t t; memset(&t, 0, sizeof t);
    ui_init(&U); config_default(&C); CHECK(!C.commissioned, "factory settings are not commissioned");
    key(K_ENT, 3200); key(K_ENT, 1700); CHECK(last_req == UI_SAVE && C.commissioned, "saving the menu commissions");
    key(K_ENT, 3200); key(K_DN, 60); key(K_DN, 60); key(K_ENT, 80); CHECK(last_req == UI_LEARN && U.state == 3, "learn %d %d item %d", last_req, U.state, U.item);
    config_default(&C); key(K_ENT, 1700); key(K_ENT, 3200); key(K_DN, 60); key(K_DN, 60); key(K_ENT, 80); CHECK(U.state == 3 && !C.commissioned, "starting to learn commissions"); key(K_ENT, 1700);
    key(K_ENT, 3200); key(K_ENT, 80); key(K_UP, 80); key(K_ENT, 80); key(K_DN, 60); key(K_DN, 60); key(K_ENT, 80); CHECK(U.state == 1 && U.item == 11, "learning with unsaved edits %d %d", U.state, U.item); T += 61000; key(0, 100);
    key(K_ENT, 3200); key(K_DN, 60); key(K_DN, 60); key(K_ENT, 80);
    key(K_ENT, 80); CHECK(last_req == UI_LEARN_OK && U.state == 3, "confirm %d", last_req); key(K_ENT, 1700); CHECK(last_req == UI_LEARN_STOP && U.state == 0, "cancel %d", last_req);
    ui_init(&U); config_default(&C);
    ui_draw(&U, &C, &t, F_COM_OPEN, 0, &s); CHECK(s.digit[0] == 0x79 && s.digit[1] == 0x3F && s.digit[2] == 0x5B, "E02");
    t.have_tap = t.valid = true; t.tap = 11; ui_draw(&U, &C, &t, 0, 0, &s); CHECK(s.digit[1] == 0x06 && s.digit[2] == 0x5B, "12");
}

int main(void)
{
    srand(1);
    struct { const char *n; void (*f)(void); } L[] = {{"positions", test_positions}, {"open wires", test_open_wires}, {"tap changes", test_changes}, {"dangerous", test_dangerous}, {"learning", test_learning}, {"4-20 mA", test_loop}, {"EEPROM", test_store}, {"Modbus", test_modbus}, {"calendar", test_time}, {"panel", test_panel}};
    for (unsigned i = 0; i < sizeof L / sizeof *L; i++) { long c = checks, f = fails; L[i].f(); printf("%-12s %8ld checks  %s\n", L[i].n, checks - c, fails == f ? "ok" : "FAILED"); }
    printf("TOTAL %ld checks, %ld failures\n", checks, fails);
    return fails != 0;
}
