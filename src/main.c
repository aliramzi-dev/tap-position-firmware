/* TP-100 board support and main loop. STM32G030C8T6, 64 MHz, no HAL. Pin map: docs/pinmap.md */
#include "stm32g0xx.h"
#include "app.h"
#include <string.h>

#define BIT(n)        (1u << (n))
#define SET(p, n)     ((p)->BSRR = BIT(n))
#define CLR(p, n)     ((p)->BSRR = BIT((n) + 16))
#define OUT(p, n, v)  ((p)->BSRR = (v) ? BIT(n) : BIT((n) + 16))

static volatile uint32_t ms;
static seg_t shown;
static config_t cfg;
static tap_t tap;
static store_t store;
static ui_t ui;
static uint16_t supply_mv;
static uint32_t loop_ua, loop_test_ua;
static uint8_t fault;
static bool loop_fault, time_ok, rtc_ok, maintenance, moved_while_off;
static uint32_t save_due, last_save, test_ms;             /* ms, 0 = nothing pending */
static uint16_t log_select;
static bool rebase;                                       /* next confirmed tap is a new reference, not a movement */

#define TEST_LIMIT_MS 300000u     /* a remote loop test ends by itself */

/* ------------------------------------------------------------------ pins */
static void pin(GPIO_TypeDef *p, uint32_t n, uint32_t mode, uint32_t af)          /* 0 in, 1 out, 2 alternate, 3 analog */
{
    p->AFR[n >> 3] = (p->AFR[n >> 3] & ~(0xFu << (n % 8 * 4))) | af << (n % 8 * 4);
    p->MODER = (p->MODER & ~(3u << n * 2)) | mode << n * 2;
}

static GPIO_TypeDef *const SEG_P[8] = {GPIOB, GPIOB, GPIOA, GPIOA, GPIOA, GPIOA, GPIOB, GPIOB};
static const uint8_t SEG_N[8] = {15, 14, 4, 5, 6, 7, 0, 1};
static const uint8_t DIG_N[3] = {12, 13, 11};                                     /* port B, high = digit on */

static void gpio_init(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN | RCC_IOPENR_GPIODEN | RCC_IOPENR_GPIOFEN;
    (void)RCC->IOPENR;
    for (int i = 0; i < 8; i++) { CLR(SEG_P[i], SEG_N[i]); pin(SEG_P[i], SEG_N[i], 1, 0); }
    for (int i = 0; i < 3; i++) { CLR(GPIOB, DIG_N[i]); pin(GPIOB, DIG_N[i], 1, 0); }
    SET(GPIOB, 4); SET(GPIOB, 5); SET(GPIOD, 1);                                  /* LEDs are active low */
    pin(GPIOB, 4, 1, 0); pin(GPIOB, 5, 1, 0); pin(GPIOD, 1, 1, 0);
    CLR(GPIOD, 2); pin(GPIOD, 2, 1, 0);                                           /* relay off = alarm until proven healthy */
    SET(GPIOA, 15); pin(GPIOA, 15, 1, 0);                                         /* low range on */
    GPIOA->PUPDR &= ~(3u << 30);
    pin(GPIOD, 3, 3, 0);                                                          /* COM_BIAS high impedance */
    pin(GPIOB, 10, 0, 0); pin(GPIOB, 2, 0, 0); pin(GPIOF, 1, 0, 0);               /* keys, external pull-ups */
    pin(GPIOD, 0, 0, 0);                                                          /* LOOP_FLT, low = no current */
    for (uint32_t n = 0; n < 4; n++) pin(GPIOA, n, 3, 0);
    pin(GPIOA, 8, 2, 2);                                                          /* TIM1_CH1 */
    pin(GPIOB, 6, 2, 0); pin(GPIOB, 7, 2, 0); pin(GPIOB, 3, 2, 4);                /* USART1 TX RX DE */
    GPIOB->OTYPER |= BIT(8) | BIT(9);
    pin(GPIOB, 8, 2, 6); pin(GPIOB, 9, 2, 6);                                     /* I2C1 */
}

static uint8_t keys(void)
{
    return (uint8_t)((GPIOB->IDR & BIT(10) ? 0 : K_UP) | (GPIOB->IDR & BIT(2) ? 0 : K_DN) | (GPIOF->IDR & BIT(1) ? 0 : K_ENT));
}

/* ------------------------------------------------------------------ time base and display multiplex */
static bool wait_flag(volatile const uint32_t *r, uint32_t mask, uint32_t want, uint32_t loops)
{
    while ((*r & mask) != want) if (!loops--) return false;
    return true;
}

static void fail(void) { for (;;) { } }

static void clock_init(void)
{
    RCC->APBENR1 |= RCC_APBENR1_PWREN | RCC_APBENR1_RTCAPBEN;
    RCC->APBENR2 |= RCC_APBENR2_SYSCFGEN;
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | 2u | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN;
    if (!wait_flag(&FLASH->ACR, FLASH_ACR_LATENCY, 2, 100000)) fail();
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_1 | 8u << RCC_PLLCFGR_PLLN_Pos | 1u << RCC_PLLCFGR_PLLR_Pos | RCC_PLLCFGR_PLLREN;     /* 16 MHz * 8 / 2 */
    RCC->CR |= RCC_CR_PLLON;
    if (!wait_flag(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY, 100000)) fail();
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_1;
    if (!wait_flag(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_1, 100000)) fail();
    SystemCoreClock = 64000000;
    SysTick_Config(64000);
}

void SysTick_Handler(void)
{
    static uint8_t d;
    ms++;
    GPIOB->BSRR = (BIT(12) | BIT(13) | BIT(11)) << 16;                            /* blank, change segments, light next digit */
    if (++d > 2) d = 0;
    uint8_t s = shown.digit[d];
    for (int i = 0; i < 8; i++) OUT(SEG_P[i], SEG_N[i], s >> i & 1);
    SET(GPIOB, DIG_N[d]);
}

static void kick(void) { IWDG->KR = 0xAAAA; }
void ee_idle(void) { kick(); }

/* ------------------------------------------------------------------ analog inputs */
static void adc_init(void)
{
    RCC->APBENR2 |= RCC_APBENR2_ADCEN;
    ADC1->CFGR2 = ADC_CFGR2_CKMODE_1 | ADC_CFGR2_OVSE | 7u << ADC_CFGR2_OVSR_Pos | 4u << ADC_CFGR2_OVSS_Pos;      /* PCLK/4 = 16 MHz, 256x, >>4 */
    ADC1->CR = ADC_CR_ADVREGEN;
    for (volatile uint32_t i = 0; i < 2000; i++) { }
    ADC1->CR |= ADC_CR_ADCAL;
    if (!wait_flag(&ADC1->CR, ADC_CR_ADCAL, 0, 100000)) fail();
    ADC1->SMPR = 7;                                                               /* 160.5 cycles, 10 k source with 100 nF at the pin */
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    if (!wait_flag(&ADC1->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY, 100000)) fail();
}

static bool adc(uint32_t ch, uint16_t *v)                                         /* 2.8 ms */
{
    ADC1->ISR = ADC_ISR_CCRDY | ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    ADC1->CHSELR = BIT(ch);
    if (!wait_flag(&ADC1->ISR, ADC_ISR_CCRDY, ADC_ISR_CCRDY, 10000)) return false;
    ADC1->CR |= ADC_CR_ADSTART;
    bool ok = wait_flag(&ADC1->ISR, ADC_ISR_EOC, ADC_ISR_EOC, 100000) && !(ADC1->ISR & ADC_ISR_OVR);
    if (!ok) {
        ADC1->CR |= ADC_CR_ADSTP;
        if (!wait_flag(&ADC1->CR, ADC_CR_ADSTP | ADC_CR_ADSTART, 0, 100000)) fail();      /* does not stop: restart the part */
    }
    *v = (uint16_t)ADC1->DR;
    return ok;
}

static bool read_frame(frame_t *f) { return adc(0, &f->hi) && adc(1, &f->com) && adc(2, &f->lo); }
static void bias(int v)                                                           /* -1 high impedance, 0 low, 1 high */
{
    if (v >= 0) OUT(GPIOD, 3, v);
    pin(GPIOD, 3, v < 0 ? 3 : 1, 0);
}

/* ------------------------------------------------------------------ 4-20 mA: 976.6 Hz, 16 bit. Pin low = LED on = current */
static void pwm_init(void)
{
    RCC->APBENR2 |= RCC_APBENR2_TIM1EN;
    (void)RCC->APBENR2;
    TIM1->ARR = 65535;
    TIM1->CCR1 = 0;
    TIM1->CCMR1 = 6u << TIM_CCMR1_OC1M_Pos | TIM_CCMR1_OC1PE;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1P;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

/* ------------------------------------------------------------------ I2C EEPROM */
static void i2c_init(void)
{
    RCC->APBENR1 |= RCC_APBENR1_I2C1EN;
    (void)RCC->APBENR1;
    I2C1->CR1 = 0;
    I2C1->TIMINGR = 0x10C21831;                                                   /* 400 kHz from 64 MHz */
    I2C1->CR1 = I2C_CR1_PE;
}

static bool i2c_wait(uint32_t mask)
{
    for (uint32_t t0 = ms; ms - t0 < 5;) {
        uint32_t s = I2C1->ISR;
        if (s & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO)) return false;
        if (s & mask) return true;
    }
    return false;
}

static bool i2c_end(bool ok)
{
    if (!ok) I2C1->CR2 |= I2C_CR2_STOP;
    for (uint32_t t0 = ms; !(I2C1->ISR & I2C_ISR_STOPF) && ms - t0 < 5;) { }
    if (!(I2C1->ISR & I2C_ISR_STOPF) || (I2C1->ISR & (I2C_ISR_BERR | I2C_ISR_ARLO))) { i2c_init(); ok = false; }
    I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
    return ok;
}

#define EE_ADDR 0xA0u
static bool ee_start(uint32_t a, uint32_t extra, bool autoend)
{
    I2C1->CR2 = EE_ADDR | (2 + extra) << I2C_CR2_NBYTES_Pos | (autoend ? I2C_CR2_AUTOEND : 0) | I2C_CR2_START;
    if (!i2c_wait(I2C_ISR_TXIS)) return false;
    I2C1->TXDR = a >> 8 & 0xFF;
    if (!i2c_wait(I2C_ISR_TXIS)) return false;
    I2C1->TXDR = a & 0xFF;
    return true;
}

static bool ee_ready(void)                                                        /* acknowledge polling, 5 ms write cycle */
{
    for (uint32_t t0 = ms; ms - t0 < 20;) {
        I2C1->CR2 = EE_ADDR | I2C_CR2_AUTOEND | I2C_CR2_START;                    /* address only */
        for (uint32_t t1 = ms; !(I2C1->ISR & I2C_ISR_STOPF) && ms - t1 < 3;) { }
        bool nack = (I2C1->ISR & I2C_ISR_NACKF) != 0, done = (I2C1->ISR & I2C_ISR_STOPF) != 0;
        I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF;
        if (done && !nack) return true;
        if (!done) i2c_init();
    }
    return false;
}

bool ee_read(uint32_t a, uint8_t *b, uint32_t n)
{
    while (n) {
        uint32_t k = n > 128 ? 128 : n;
        if (!ee_ready()) return false;
        bool ok = ee_start(a, 0, false) && i2c_wait(I2C_ISR_TC);
        if (ok) {
            I2C1->CR2 = EE_ADDR | I2C_CR2_RD_WRN | k << I2C_CR2_NBYTES_Pos | I2C_CR2_AUTOEND | I2C_CR2_START;
            for (uint32_t i = 0; i < k && ok; i++) { ok = i2c_wait(I2C_ISR_RXNE); if (ok) b[i] = (uint8_t)I2C1->RXDR; }
        }
        if (!i2c_end(ok)) return false;
        a += k; b += k; n -= k;
    }
    return true;
}

bool ee_write(uint32_t a, const uint8_t *b, uint32_t n)
{
    if (!ee_ready()) return false;
    bool ok = ee_start(a, n, true);
    for (uint32_t i = 0; i < n && ok; i++) { ok = i2c_wait(I2C_ISR_TXIS); if (ok) I2C1->TXDR = b[i]; }
    return i2c_end(ok) && ee_ready();
}

/* ------------------------------------------------------------------ RS-485
 * TIM14 restarts with every received byte; when it expires (3.5 characters) the frame is handed over in one piece, so the
 * main loop may be busy measuring. rx = byte collector of the interrupt, frame = complete request and then the answer. */
#define RX_MAX 256u
static uint8_t rx[RX_MAX], frame[RX_MAX + 4];
static volatile uint32_t rx_n, frame_n;                                           /* frame_n != 0: frame belongs to the main loop */
static volatile bool rx_bad, tx_busy, rx_newer;                                   /* rx_newer: another frame ended while one was being served */
static const uint8_t *tx_p;
static volatile uint32_t tx_left;
static uint32_t com_ms;

static void uart_init(void)
{
    static const uint32_t BAUD[4] = {9600, 19200, 38400, 115200};
    static const uint16_t GAP_US[4] = {4011, 2006, 1750, 1750};                   /* t3.5 of the Modbus serial line specification */
    RCC->APBENR2 |= RCC_APBENR2_USART1EN | RCC_APBENR2_TIM14EN;
    (void)RCC->APBENR2;
    NVIC_DisableIRQ(USART1_IRQn);
    NVIC_DisableIRQ(TIM14_IRQn);
    USART1->CR1 &= ~USART_CR1_UE;                                                 /* the fields below are writable only while UE is 0 */
    USART1->CR1 = 0;
    USART1->BRR = (64000000u + BAUD[cfg.baud] / 2) / BAUD[cfg.baud];
    USART1->CR2 = cfg.parity ? 0 : USART_CR2_STOP_1;                              /* no parity: two stop bits */
    USART1->CR3 = USART_CR3_DEM;
    USART1->CR1 = 8u << USART_CR1_DEAT_Pos | 8u << USART_CR1_DEDT_Pos | (cfg.parity ? USART_CR1_M0 | USART_CR1_PCE : 0) |
                  (cfg.parity == 2 ? USART_CR1_PS : 0) | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE;
    USART1->CR1 |= USART_CR1_UE;
    TIM14->CR1 = TIM_CR1_OPM | TIM_CR1_URS;
    TIM14->PSC = 63;                                                              /* 1 us */
    TIM14->ARR = GAP_US[cfg.baud];
    TIM14->EGR = TIM_EGR_UG;
    TIM14->SR = 0;
    TIM14->DIER = TIM_DIER_UIE;
    rx_n = frame_n = tx_left = 0;
    rx_bad = tx_busy = false;
    NVIC_SetPriority(USART1_IRQn, 0);
    NVIC_SetPriority(TIM14_IRQn, 0);
    NVIC_EnableIRQ(USART1_IRQn);
    NVIC_EnableIRQ(TIM14_IRQn);
}

static void gap_restart(void)
{
    TIM14->CR1 &= ~TIM_CR1_CEN;
    TIM14->EGR = TIM_EGR_UG;
    TIM14->SR = 0;
    TIM14->CR1 |= TIM_CR1_CEN;
}

void TIM14_IRQHandler(void)
{
    TIM14->SR = 0;
    if (rx_n && frame_n) rx_newer = true;
    /* requests to other stations never occupy the buffer */
    if (rx_n && !rx_bad && !frame_n && !tx_busy && (rx[0] == cfg.address || rx[0] == 0)) { memcpy(frame, rx, rx_n); frame_n = rx_n; rx_newer = false; }
    rx_n = 0;
    rx_bad = false;
}

void USART1_IRQHandler(void)
{
    uint32_t s = USART1->ISR;
    if (s & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) {
        USART1->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
        if (!tx_busy) { rx_bad = true; gap_restart(); }
    }
    if (s & USART_ISR_RXNE_RXFNE) {
        uint8_t b = (uint8_t)USART1->RDR;
        if (!tx_busy) {                                                           /* the receiver output floats while we transmit */
            if (rx_n < RX_MAX) rx[rx_n++] = b; else rx_bad = true;
            gap_restart();
        }
    }
    if ((USART1->CR1 & USART_CR1_TXEIE_TXFNFIE) && (s & USART_ISR_TXE_TXFNF)) {
        if (tx_left) { USART1->TDR = *tx_p++; tx_left--; }
        if (!tx_left) USART1->CR1 = (USART1->CR1 & ~USART_CR1_TXEIE_TXFNFIE) | USART_CR1_TCIE;      /* writing TDR has cleared TC */
    } else if ((USART1->CR1 & USART_CR1_TCIE) && (s & USART_ISR_TC)) {
        USART1->CR1 &= ~USART_CR1_TCIE;
        frame_n = 0;
        tx_busy = false;
    }
}

/* ------------------------------------------------------------------ clock with battery (super capacitor) */
#define TIME_SET 0x54503130u
static bool rtc_sync(void)                                                        /* shadow registers follow the calendar */
{
    RTC->WPR = 0xCA; RTC->WPR = 0x53;
    RTC->ICSR &= ~RTC_ICSR_RSF;
    RTC->WPR = 0xFF;
    for (uint32_t t0 = ms; ms - t0 < 10;) if (RTC->ICSR & RTC_ICSR_RSF) return true;
    return false;
}

static void rtc_init(void)
{
    PWR->CR1 |= PWR_CR1_DBP;
    if ((RCC->BDCR & (RCC_BDCR_RTCSEL | RCC_BDCR_RTCEN)) != (RCC_BDCR_RTCSEL_0 | RCC_BDCR_RTCEN)) {
        RCC->BDCR |= RCC_BDCR_BDRST;                                              /* also clears the "time is set" marker */
        RCC->BDCR &= ~RCC_BDCR_BDRST;
        RCC->BDCR |= RCC_BDCR_LSEDRV_0 | RCC_BDCR_LSEON;
    }
    for (uint32_t t0 = ms; !(RCC->BDCR & RCC_BDCR_LSERDY) && ms - t0 < 2500;) kick();
    if (!(RCC->BDCR & RCC_BDCR_LSERDY)) return;
    RCC->BDCR |= RCC_BDCR_RTCSEL_0 | RCC_BDCR_RTCEN;
    rtc_ok = true;
    time_ok = TAMP->BKP0R == TIME_SET && rtc_sync();
}

static uint32_t bcd(uint32_t v) { return v / 10 << 4 | v % 10; }
static uint8_t dec(uint32_t v) { return (uint8_t)((v >> 4) * 10 + (v & 15)); }

static bool rtc_settable(uint32_t t) { return rtc_ok && t >= 946684800u && t < 4102444800u; }      /* 2000 .. 2099 */

static uint32_t rtc_read(void)
{
    uint32_t tr, dr;
    do { tr = RTC->TR; dr = RTC->DR; } while (tr != RTC->TR || dr != RTC->DR);
    caltime_t c = {dec(dr >> 16 & 0xFF), dec(dr >> 8 & 0x1F), dec(dr & 0x3F), dec(tr >> 16 & 0x3F), dec(tr >> 8 & 0x7F), dec(tr & 0x7F), 0};
    return cal_to_unix(&c);
}

static bool rtc_set(uint32_t t)
{
    if (!rtc_settable(t)) return false;
    caltime_t c;
    unix_to_cal(t, &c);
    time_ok = false;
    TAMP->BKP0R = 0;                                                              /* a reset from here on leaves "time not set" */
    RTC->WPR = 0xCA; RTC->WPR = 0x53;
    RTC->ICSR |= RTC_ICSR_INIT;
    bool ok = false;
    for (uint32_t t0 = ms; !ok && ms - t0 < 5;) ok = (RTC->ICSR & RTC_ICSR_INITF) != 0;
    if (ok) {
        RTC->PRER = 255u;                                                         /* synchronous part first, then both */
        RTC->PRER = 127u << RTC_PRER_PREDIV_A_Pos | 255u;
        RTC->TR = bcd(c.hh) << 16 | bcd(c.mi) << 8 | bcd(c.ss);
        RTC->DR = bcd(c.yy) << 16 | (uint32_t)c.wd << 13 | bcd(c.mo) << 8 | bcd(c.dd);
    }
    RTC->ICSR &= ~RTC_ICSR_INIT;
    RTC->WPR = 0xFF;
    if (!ok || !rtc_sync() || rtc_read() - t > 1) return false;                   /* read back, one second may have passed */
    TAMP->BKP0R = TIME_SET;
    time_ok = true;
    return true;
}

static uint32_t now_unix(void)                                                    /* uptime in seconds while the clock was never set */
{
    return time_ok ? rtc_read() : ms / 1000;
}

/* ------------------------------------------------------------------ events */
static bool event(uint8_t type, int from, int to)
{
    event_t e = {0, now_unix(), tap.ops, type, (int16_t)from, (int16_t)to, time_ok};
    return store.ok && store_event(&store, &e);
}

/* ------------------------------------------------------------------ settings: the only place that changes cfg */
static config_t saved;
static bool trusted(void) { return store.cfg_ok && cfg.commissioned; }
static void apply(const config_t *n, uint32_t delay)
{
    if (!config_same_map(&cfg, n)) { tap_remap(&tap); rebase = true; }            /* the old index means another tap now */
    cfg = *n;
    if (!store.cfg_ok || memcmp(&cfg, &saved, sizeof cfg)) save_due = (ms + delay) | 1;
    else save_due = 0;
}

static void save_poll(void)
{
    if (!save_due || (int32_t)(ms - save_due) < 0 || (last_save && ms - last_save < 5000)) return;      /* bundles edits, limits wear */
    save_due = 0;
    last_save = ms | 1;
    bool ok = store_config(&store, &cfg);
    if (ok) saved = cfg;
    (void)event(EV_CONFIG, 0, ok);
}

/* ------------------------------------------------------------------ Modbus register map, see docs/MODBUS.md */
static uint32_t stage_time, check_time, req_time;                                 /* req_time: one clock reading per request */
static bool rd_input(uint16_t r, uint16_t *v)
{
    static event_t e;
    switch (r) {
    case 0: *v = (uint16_t)(int16_t)(tap.have_tap ? tap_number(&cfg, tap.tap) : -32768); break;
    case 1: *v = tap.have_tap ? tap.tap + 1u : 0; break;
    case 2: *v = (uint16_t)((tap.valid && !tap.moving && !tap.fault && trusted() && !maintenance) | (fault != F_NONE) << 1 | loop_fault << 2 | time_ok << 3 | store.ok << 4 | tap.learning << 5 | tap.low_range << 6 |
                    cfg.table_ok << 7 | tap.moving << 8 | maintenance << 9 | trusted() << 10 | moved_while_off << 11); break;
    case 3: *v = fault; break;
    case 4: *v = (uint16_t)loop_ua; break;
    case 5: *v = (uint16_t)(tap.ops >> 16); break;
    case 6: *v = (uint16_t)tap.ops; break;
    case 7: *v = (uint16_t)(tap.chain_ohm > 65535 ? 65535 : tap.chain_ohm); break;
    case 8: *v = (uint16_t)(((uint32_t)tap.ratio * 10000u + 32767u) / 65535u); break;
    case 9: *v = supply_mv; break;
    case 10: *v = (uint16_t)(req_time >> 16); break;
    case 11: *v = (uint16_t)req_time; break;
    case 12: *v = (uint16_t)store.count; break;
    case 13: *v = FW_VERSION; break;
    case 14: *v = tap.learn_n; break;
    case 20: if (!store_get(&store, log_select, &e)) memset(&e, 0, sizeof e); *v = (uint16_t)(e.seq >> 16); break;    /* record is latched here */
    case 21: *v = (uint16_t)e.seq; break;
    case 22: *v = (uint16_t)(e.time >> 16); break;
    case 23: *v = (uint16_t)e.time; break;
    case 24: *v = (uint16_t)(e.type | e.time_ok << 8); break;
    case 25: *v = (uint16_t)(int16_t)e.from; break;
    case 26: *v = (uint16_t)(int16_t)e.to; break;
    case 27: *v = (uint16_t)e.ops; break;
    case 28: *v = (uint16_t)(e.ops >> 16); break;
    default: return false;
    }
    return true;
}

static bool rd_hold(uint16_t r, uint16_t *v)
{
    switch (r) {
    case 0: *v = cfg.address; break;
    case 1: *v = cfg.baud; break;
    case 2: *v = cfg.parity; break;
    case 3: *v = cfg.taps; break;
    case 4: *v = (uint16_t)(int16_t)cfg.first; break;
    case 5: *v = cfg.reverse; break;
    case 6: *v = cfg.settle_ms; break;
    case 7: *v = cfg.stuck_s; break;
    case 8: *v = cfg.fault_mode; break;
    case 9: *v = (uint16_t)loop_test_ua; break;
    case 10: *v = cfg.duty4; break;
    case 11: *v = cfg.duty20; break;
    case 12: *v = (uint16_t)(req_time >> 16); break;
    case 13: *v = (uint16_t)req_time; break;
    case 14: *v = log_select; break;
    case 15: *v = 0; break;
    default:
        if (r >= 32 && r < 32 + MAX_TAPS) { *v = cfg.table[r - 32]; break; }
        return false;
    }
    return true;
}

static uint8_t wr_hold(uint16_t r, uint16_t v, bool commit)
{
    config_t c = cfg;
    switch (r) {
    case 0: c.address = (uint8_t)v; if (v > 255) return 3; break;
    case 1: c.baud = (uint8_t)v; if (v > 3) return 3; break;
    case 2: c.parity = (uint8_t)v; if (v > 2) return 3; break;
    case 3: if (v < 2 || v > MAX_TAPS) return 3; if (c.taps != v) c.table_ok = 0; c.taps = (uint8_t)v; c.commissioned = 1; break;
    case 4: if ((int16_t)v < -99 || (int16_t)v > 99) return 3; c.first = (int8_t)(int16_t)v; break;
    case 5: if (v > 1) return 3; if (c.reverse != v) c.table_ok = 0; c.reverse = (uint8_t)v; break;
    case 6: c.settle_ms = v; break;
    case 7: c.stuck_s = v; break;
    case 8: if (v > 2) return 3; c.fault_mode = (uint8_t)v; break;
    case 9: if (v && (v < 2000 || v > 22000)) return 3; if (commit) { loop_test_ua = v; test_ms = ms; } return 0;      /* 0 = normal operation */
    case 10: c.duty4 = v; break;
    case 11: c.duty20 = v; break;
    case 12: if (commit) stage_time = (uint32_t)v << 16; else check_time = (uint32_t)v << 16; return 0;
    case 13:                                                                      /* low word sets the clock */
        if (!rtc_ok) return 4;
        if (commit) return rtc_set(stage_time | v) ? 0 : 4;
        { bool good = rtc_settable((check_time ? check_time : stage_time) | v); check_time = 0; return good ? 0 : 3; }
    case 14: if (commit) log_select = v; return 0;
    case 15:
        if (v != 0xA501 && v != 0xA502 && v != 0xA503 && v != 0xA504 && v != 0xA505) return 3;
        if (v == 0xA505 && !learn_ready(&tap, &cfg)) return 3;
        if (!commit) return 0;
        if (v == 0xA501) learn_start(&tap);
        if (v == 0xA502) tap.learning = false;
        if (v == 0xA503) { config_default(&c); apply(&c, 50); }
        if (v == 0xA505 && learn_accept(&tap, &c)) { c.commissioned = 1; apply(&c, 50); }
        if (v == 0xA504) {                                                        /* cleared only when the cleared value is stored */
            uint32_t old = tap.ops;
            tap.ops = 0;
            if (!event(EV_CONFIG, 0, 4)) { tap.ops = old; return 4; }
        }
        return 0;
    default: return 2;
    }
    if (!config_valid(&c)) return 3;
    if (commit) apply(&c, 50);
    return 0;
}
/* the clock and the commands can fail on their own: never mixed with other registers */
static bool wr_range(uint16_t r, uint16_t n) { return n == 1 || r + n <= 12 || (r == 12 && n == 2); }
static const mb_map_t MAP = {rd_input, rd_hold, wr_range, wr_hold};

static void serial_poll(void)
{
    static uint8_t baud = 0xFF, parity;
    if (tx_busy) {
        if ((int32_t)(ms - com_ms) > 600) uart_init();                            /* 256 characters at 9600 take 300 ms */
        return;
    }
    if (baud != cfg.baud || parity != cfg.parity) {                               /* after the answer has left at the old speed */
        baud = cfg.baud;
        parity = cfg.parity;
        uart_init();
        return;
    }
    if (!frame_n) return;
    req_time = now_unix();
    check_time = 0;
    uint32_t len = modbus_handle(&MAP, cfg.address, frame, frame_n, RX_MAX);
    NVIC_DisableIRQ(USART1_IRQn);
    NVIC_DisableIRQ(TIM14_IRQn);
    __DSB();
    __ISB();
    bool late = rx_newer || rx_n || (USART1->ISR & (USART_ISR_BUSY | USART_ISR_RXNE_RXFNE)) != 0;
    if (len && !late) {
        tx_p = frame;
        tx_left = len;
        tx_busy = true;
    }
    NVIC_EnableIRQ(TIM14_IRQn);
    NVIC_EnableIRQ(USART1_IRQn);
    if (!tx_busy) { frame_n = 0; return; }                                        /* not for us, or the master has already gone on */
    com_ms = ms | 1;
    USART1->CR1 |= USART_CR1_TXEIE_TXFNFIE;
}

/* ------------------------------------------------------------------ measuring sequence, one step per call */
static void measure_poll(void)
{
    enum { M_RUN, M_HIGH, M_UP, M_DOWN, M_REST };
    static uint8_t st;
    static uint32_t t0, last;
    static bool low = true;
    static frame_t df;
    static uint16_t ch, cl;
    bool ok = true;
    switch (st) {
    case M_RUN:
        if (low != tap.low_range) { low = tap.low_range; OUT(GPIOA, 15, low); t0 = ms; return; }
        if (ms - t0 < 25) return;                                                 /* input filter after a range change */
        { frame_t f; ok = read_frame(&f); if (ok) tap_sample(&tap, &cfg, &f, low, ms); }
        if (ok && (ms - last >= 2000 || (tap.want_diag && ms - last >= 250))) { CLR(GPIOA, 15); t0 = ms; st = M_HIGH; }
        break;
    case M_HIGH: if (ms - t0 < 30) return; ok = read_frame(&df); bias(1); t0 = ms; st = M_UP; break;
    case M_UP:   if (ms - t0 < 60) return; ok = adc(1, &ch); bias(0); t0 = ms; st = M_DOWN; break;
    case M_DOWN: if (ms - t0 < 60) return; ok = adc(1, &cl); bias(-1); if (ok) tap_diagnose(&tap, &cfg, &df, ch, cl, ms); t0 = ms; st = M_REST; break;
    default:
        if (ms - t0 < 60) return;
        low = tap.low_range;
        OUT(GPIOA, 15, low);
        last = t0 = ms;
        st = M_RUN;
    }
    if (!ok) {                                                                    /* converter failed: drop the whole measurement */
        bias(-1);
        tap_lost(&tap);
        t0 = ms;
        st = M_REST;
    }
}

static void outputs_poll(void)
{
    static uint32_t drive_ms, low_ms;
    static bool driving, booted;
    static uint8_t logged;
    static int shown_tap;

    int32_t d = ui_loop_duty(&ui);
    if (loop_test_ua && ms - test_ms > TEST_LIMIT_MS) loop_test_ua = 0;
    bool was = maintenance;
    maintenance = d >= 0 || loop_test_ua;
    if (was && !maintenance) driving = false;                                     /* qualify the loop feedback again */

    uint32_t ua = loop_test_ua ? loop_test_ua : loop_target_ua(&cfg, &tap, tap.fault != F_NONE || !tap.valid || !trusted());
    uint32_t duty = d >= 0 ? (uint32_t)d : loop_duty(&cfg, ua);
    loop_ua = d >= 0 ? (uint32_t)(4000 + (d - (int32_t)cfg.duty4) * 16000 / ((int32_t)cfg.duty20 - cfg.duty4)) : ua;
    if (maintenance) { CLR(GPIOD, 2); CLR(GPIOB, 5); }                            /* contact opens before a forced current flows */
    TIM1->CCR1 = duty;

    static bool settled;
    if (!driving) { driving = true; settled = false; drive_ms = ms; low_ms = 0; }
    /* U11B lights U12 when ISENSE is below VTH, so PD0 low = no loop current. If the loop-side supply VL itself dies, PD0 stays
       high: the receiver then sees 0 mA, which a 4-20 mA input reports as a fault by itself (see docs/FIRMWARE-fa.md). */
    bool flt = !(GPIOD->IDR & BIT(0));
    if (!flt) { low_ms = 0; loop_fault = false; } else if (!low_ms) low_ms = ms | 1;
    if (!settled && ms - drive_ms >= 1500) settled = true;                        /* filter 0.4 s, supply, comparator */
    if (settled && low_ms && (int32_t)(ms - low_ms) >= 500) loop_fault = true;    /* stays until the current is back */

    uint8_t f = tap.fault;
    static uint32_t wait_ms;
    if (tap.have_tap || tap.learning || f) wait_ms = ms;
    if (!f && ms - wait_ms > 15000) f = F_NO_SIGNAL;
    if (!f && !store.ok) f = F_EEPROM;
    if (!f && !trusted()) f = F_SETUP;                                         /* E10: never commissioned, or both copies damaged */
    if (!f && loop_fault) f = F_LOOP_OPEN;
    fault = f;

    if (tap.valid && !tap.moving && (!booted || tap.changed || rebase)) {
        int n = tap_number(&cfg, tap.tap);
        if (tap.changed) (void)event(EV_TAP, shown_tap, n);
        else if (booted || rebase) (void)event(EV_BASE, n, n);
        else {
            moved_while_off = store.have_last && store.last_tap != n;             /* operations while unpowered are not counted, only flagged */
            (void)event(EV_BOOT, store.have_last ? store.last_tap : n, n);
        }
        booted = true;
        rebase = false;
        shown_tap = n;
    }
    if (tap.valid && !tap.moving) shown_tap = tap_number(&cfg, tap.tap);
    tap.changed = false;
    if (f != logged) { (void)event(f ? EV_FAULT : EV_CLEAR, logged, f); logged = f; }

    bool healthy = f == F_NONE && tap.valid && !maintenance && settled;
    OUT(GPIOD, 2, healthy);                                                       /* energised = healthy */
    OUT(GPIOB, 5, healthy);
    OUT(GPIOB, 4, ms / 500 & 1);
    OUT(GPIOD, 1, !com_ms || (int32_t)(ms - com_ms) > 100);
}

int main(void)
{
    gpio_init();
    IWDG->KR = 0xCCCC; IWDG->KR = 0x5555; IWDG->PR = 4; IWDG->RLR = 1500; kick();        /* about 3 s, running before anything can hang */
    clock_init();
    pwm_init();
    adc_init();
    i2c_init();
    rtc_init();
    (void)store_load(&store, &cfg);
    saved = cfg;
    tap_init(&tap, store.ops);
    ui_init(&ui);
    uint32_t t5 = 0;
    for (;;) {
        kick();
        measure_poll();
        outputs_poll();
        config_t n = cfg;
        uint8_t req = ui_keys(&ui, &n, keys(), ms);
        if (req == UI_SAVE) apply(&n, 0);
        if (req == UI_LEARN) learn_start(&tap);
        if (req == UI_LEARN_STOP) tap.learning = false;
        n = cfg;
        if (req == UI_LEARN_OK && learn_accept(&tap, &n)) { n.commissioned = 1; apply(&n, 0); }
        if (!tap.learning && ui.state == 3) ui.state = 0;                         /* learning ended here or over Modbus */
        serial_poll();
        save_poll();
        seg_t s;
        ui_draw(&ui, &cfg, &tap, fault, ms, &s);
        shown = s;
        if (ms - t5 > 500) { t5 = ms; uint16_t v; if (adc(3, &v)) supply_mv = (uint16_t)((uint32_t)v * 6600u / ADC_FULL); }
    }
}
