/* Electronic spirit level - GD32F130C6T6 + MPU-6050
 * Buzzer PA0 (via NPN), ZERO PA4, MODE PC14, I2C0 PB6/PB7
 * LEDs: PB9/PB8 = axis 0 (+/-), PB4/PB5 = axis 1 (+/-)
 */
#include "gd32f1x0.h"
#include <math.h>

/* ---- adjust to your board ---- */
#define LED_ACTIVE_HIGH 1          /* set 0 if LEDs light on low level   */
#define VERT_UP_SIGN    (1.0f)     /* -1.0f if Y points down when upright */

#define LEDS_ALL  (GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_8 | GPIO_PIN_9)
#define BUZZ      GPIO_PIN_0
#define BTN_ZERO  GPIO_PIN_4       /* port A */
#define BTN_MODE  GPIO_PIN_14      /* port C */

#define MPU_ADDR  (0x68 << 1)
#define CAL_ADDR  0x08007C00U      /* last 1 KB page of 32 KB flash */
#define CAL_MAGIC 0x4C564C31U
#define DT        0.01f
#define ALPHA     0.98f
#define RAD2DEG   57.29578f
#define SAMPLES   200

/* ================= time ================= */
static volatile uint32_t ms;
void SysTick_Handler(void) { ms++; }
static void delay_ms(uint32_t t) { uint32_t s = ms; while (ms - s < t) {} }

/* ================= GPIO ================= */
static void leds_write(uint16_t on)
{
#if !LED_ACTIVE_HIGH
    on = (uint16_t)(~on) & LEDS_ALL;
#endif
    gpio_bit_set(GPIOB, on);
    gpio_bit_reset(GPIOB, LEDS_ALL & ~on);
}

static void gpio_setup(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_GPIOC);

    gpio_bit_reset(GPIOA, BUZZ);
    gpio_mode_set(GPIOA, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, BUZZ);
    gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_2MHZ, BUZZ);

    leds_write(0);
    gpio_mode_set(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LEDS_ALL);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_2MHZ, LEDS_ALL);

    gpio_mode_set(GPIOA, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, BTN_ZERO);
    gpio_mode_set(GPIOC, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, BTN_MODE);
}

/* ================= buzzer (non blocking) ================= */
static uint8_t  beep_left;
static uint16_t beep_len;
static uint32_t beep_t;
static uint8_t  beep_on;

static void beep(uint8_t count, uint16_t len)
{
    beep_left = count; beep_len = len; beep_on = 1; beep_t = ms;
    gpio_bit_set(GPIOA, BUZZ);
}

static void beep_task(void)
{
    if (!beep_left || ms - beep_t < beep_len) return;
    beep_t = ms;
    if (beep_on) {
        gpio_bit_reset(GPIOA, BUZZ);
        beep_on = 0;
        beep_left--;
    } else {
        gpio_bit_set(GPIOA, BUZZ);
        beep_on = 1;
    }
}

/* ================= I2C0 with timeouts ================= */
static void i2c_setup(void)
{
    uint16_t pins = GPIO_PIN_6 | GPIO_PIN_7;
    int i;

    /* free a stuck bus with 9 clock pulses */
    gpio_mode_set(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_PULLUP, pins);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_OD, GPIO_OSPEED_2MHZ, pins);
    gpio_bit_set(GPIOB, pins);
    for (i = 0; i < 9; i++) {
        gpio_bit_reset(GPIOB, GPIO_PIN_6); delay_ms(1);
        gpio_bit_set(GPIOB, GPIO_PIN_6);   delay_ms(1);
    }

    rcu_periph_clock_enable(RCU_I2C0);
    i2c_deinit(I2C0);
    gpio_af_set(GPIOB, GPIO_AF_1, pins);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, pins);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_OD, GPIO_OSPEED_50MHZ, pins);
    i2c_clock_config(I2C0, 100000, I2C_DTCY_2);
    i2c_mode_addr_config(I2C0, I2C_I2CMODE_ENABLE, I2C_ADDFORMAT_7BITS, 0x72);
    i2c_enable(I2C0);
    i2c_ack_config(I2C0, I2C_ACK_ENABLE);
}

static int wait_flag(i2c_flag_enum f)
{
    uint32_t s = ms;
    while (!i2c_flag_get(I2C0, f))
        if (ms - s > 5) return 0;
    return 1;
}

static int i2c_begin(uint32_t dir)
{
    i2c_start_on_bus(I2C0);
    if (!wait_flag(I2C_FLAG_SBSEND)) return 0;
    i2c_master_addressing(I2C0, MPU_ADDR, dir);
    if (!wait_flag(I2C_FLAG_ADDSEND)) return 0;
    i2c_flag_clear(I2C0, I2C_FLAG_ADDSEND);
    return 1;
}

static int mpu_write(uint8_t reg, uint8_t val)
{
    if (!i2c_begin(I2C_TRANSMITTER)) goto fail;
    i2c_data_transmit(I2C0, reg);
    if (!wait_flag(I2C_FLAG_TBE)) goto fail;
    i2c_data_transmit(I2C0, val);
    if (!wait_flag(I2C_FLAG_BTC)) goto fail;
    i2c_stop_on_bus(I2C0);
    delay_ms(1);
    return 1;
fail:
    i2c_stop_on_bus(I2C0);
    return 0;
}

/* n must be >= 3 */
static int mpu_read(uint8_t reg, uint8_t *buf, int n)
{
    uint32_t s = ms;
    while (i2c_flag_get(I2C0, I2C_FLAG_I2CBSY))
        if (ms - s > 5) return 0;

    i2c_ack_config(I2C0, I2C_ACK_ENABLE);
    if (!i2c_begin(I2C_TRANSMITTER)) goto fail;
    i2c_data_transmit(I2C0, reg);
    if (!wait_flag(I2C_FLAG_BTC)) goto fail;
    if (!i2c_begin(I2C_RECEIVER)) goto fail;

    while (n > 3) {
        if (!wait_flag(I2C_FLAG_RBNE)) goto fail;
        *buf++ = i2c_data_receive(I2C0);
        n--;
    }
    if (!wait_flag(I2C_FLAG_BTC)) goto fail;
    i2c_ack_config(I2C0, I2C_ACK_DISABLE);
    *buf++ = i2c_data_receive(I2C0);
    if (!wait_flag(I2C_FLAG_BTC)) goto fail;
    i2c_stop_on_bus(I2C0);
    *buf++ = i2c_data_receive(I2C0);
    *buf   = i2c_data_receive(I2C0);
    return 1;
fail:
    i2c_stop_on_bus(I2C0);
    return 0;
}

/* ================= sensor ================= */
static float acc[3], gyr[3], bias[3];

static int mpu_setup(void)
{
    i2c_setup();
    delay_ms(20);
    return mpu_write(0x6B, 0x00) &&   /* wake up          */
           mpu_write(0x19, 9)    &&   /* 100 Hz           */
           mpu_write(0x1A, 3)    &&   /* low-pass ~44 Hz  */
           mpu_write(0x1B, 0x00) &&   /* +-250 deg/s      */
           mpu_write(0x1C, 0x00);     /* +-2 g            */
}

static int mpu_sample(void)
{
    uint8_t b[14];
    int i;
    if (!mpu_read(0x3B, b, 14)) return 0;
    for (i = 0; i < 3; i++) {
        acc[i] = (int16_t)((b[2*i] << 8) | b[2*i+1]) / 16384.0f;
        gyr[i] = (int16_t)((b[8+2*i] << 8) | b[9+2*i]) / 131.0f - bias[i];
    }
    return 1;
}

static void gyro_calibrate(void)
{
    int attempt, n, i, moved;
    for (attempt = 0; attempt < 3; attempt++) {
        float sum[3] = {0}, first[3] = {0};
        moved = 0;
        bias[0] = bias[1] = bias[2] = 0;
        for (n = 0; n < SAMPLES; n++) {
            delay_ms(10);
            if (!mpu_sample()) return;
            for (i = 0; i < 3; i++) {
                if (n == 0) first[i] = gyr[i];
                if (fabsf(gyr[i] - first[i]) > 3.0f) moved = 1;
                sum[i] += gyr[i];
            }
        }
        for (i = 0; i < 3; i++) bias[i] = sum[i] / SAMPLES;
        if (!moved) return;
        beep(1, 60);
        while (beep_left) beep_task();
    }
}

/* ================= angles ================= */
static uint8_t mode;               /* 0 = flat, 1 = vertical */
static float   ang[2];

static void accel_angles(float *a)
{
    float x = acc[0], y = acc[1], z = acc[2];
    if (mode == 0) {
        a[0] = atan2f(y, z) * RAD2DEG;
        a[1] = atan2f(-x, sqrtf(y*y + z*z)) * RAD2DEG;
    } else {
        a[0] = atan2f(VERT_UP_SIGN * x, VERT_UP_SIGN * y) * RAD2DEG;
        a[1] = atan2f(VERT_UP_SIGN * z, sqrtf(x*x + y*y)) * RAD2DEG;
    }
}

static void filter_update(void)
{
    float a[2], w[2], mag;
    int i;
    accel_angles(a);
    w[0] = mode ?  gyr[2] : gyr[0];
    w[1] = mode ? -gyr[0] : gyr[1];
    mag = sqrtf(acc[0]*acc[0] + acc[1]*acc[1] + acc[2]*acc[2]);
    for (i = 0; i < 2; i++) {
        if (fabsf(mag - 1.0f) > 0.1f) ang[i] += w[i] * DT;
        else ang[i] = ALPHA * (ang[i] + w[i] * DT) + (1.0f - ALPHA) * a[i];
    }
}

/* ================= calibration storage ================= */
typedef struct {
    uint32_t magic;
    float    off[2][2];            /* [mode][axis] */
    uint32_t sum;
} cal_t;

static cal_t cal;

static uint32_t cal_sum(const cal_t *c)
{
    const uint32_t *p = (const uint32_t *)c;
    uint32_t s = 0x5A5A5A5AU;
    unsigned i;
    for (i = 0; i < sizeof(cal_t) / 4 - 1; i++) s += p[i];
    return s;
}

static void cal_clear_ram(void)
{
    int m, a;
    cal.magic = CAL_MAGIC;
    for (m = 0; m < 2; m++)
        for (a = 0; a < 2; a++) cal.off[m][a] = 0.0f;
}

static void cal_load(void)
{
    const cal_t *f = (const cal_t *)CAL_ADDR;
    if (f->magic == CAL_MAGIC && f->sum == cal_sum(f)) cal = *f;
    else cal_clear_ram();
}

static void cal_save(void)
{
    const uint32_t *p = (const uint32_t *)&cal;
    unsigned i;
    cal.sum = cal_sum(&cal);
    fwdgt_counter_reload();
    fmc_unlock();
    fmc_flag_clear(FMC_FLAG_END);
    fmc_flag_clear(FMC_FLAG_WPERR);
    fmc_flag_clear(FMC_FLAG_PGERR);
    fmc_page_erase(CAL_ADDR);
    for (i = 0; i < sizeof(cal_t) / 4; i++)
        fmc_word_program(CAL_ADDR + 4 * i, p[i]);
    fmc_lock();
}

/* ================= buttons ================= */
typedef struct { uint8_t raw, down, pressed, released; uint32_t t; } btn_t;
static btn_t bz, bm;

static void btn_update(btn_t *b, uint8_t raw)
{
    b->pressed = b->released = 0;
    if (raw != b->raw) { b->raw = raw; b->t = ms; }
    else if (raw != b->down && ms - b->t >= 30) {
        b->down = raw;
        if (raw) b->pressed = 1; else b->released = 1;
    }
}

/* ================= application ================= */
enum { RUN, CAL_1, CAL_WAIT, CAL_2 };

static uint8_t  state = RUN, level;
static uint32_t state_t, flash_until;

static float    m_sum[2], m_first[2];
static int      m_n;

static void measure_start(uint8_t next)
{
    state = next; state_t = ms; m_n = 0;
}

/* returns 1 = done, 0 = running, -1 = never still */
static int measure_step(float *out)
{
    float a[2];
    if (ms - state_t > 10000) return -1;
    if (ms - state_t < 1000) return 0;       /* let vibrations settle */
    accel_angles(a);
    if (m_n == 0) {
        m_first[0] = a[0]; m_first[1] = a[1];
        m_sum[0] = m_sum[1] = 0;
    }
    if (fabsf(gyr[0]) > 3 || fabsf(gyr[1]) > 3 || fabsf(gyr[2]) > 3 ||
        fabsf(a[0] - m_first[0]) > 1.5f || fabsf(a[1] - m_first[1]) > 1.5f) {
        m_n = 0;
        return 0;
    }
    m_sum[0] += a[0]; m_sum[1] += a[1];
    if (++m_n < SAMPLES) return 0;
    out[0] = m_sum[0] / SAMPLES;
    out[1] = m_sum[1] / SAMPLES;
    return 1;
}

static void cancel_cal(void)
{
    state = RUN;
    beep(5, 60);                              /* cancelled / error */
}

static void buttons_task(void)
{
    static uint32_t press_t, short_t;
    static uint8_t  long_done, had_short, erase_armed;
    int go_short = 0, go_long = 0;

    btn_update(&bz, gpio_input_bit_get(GPIOA, BTN_ZERO) == RESET);
    btn_update(&bm, gpio_input_bit_get(GPIOC, BTN_MODE) == RESET);

    if (bz.pressed) {
        press_t = ms; long_done = 0;
        erase_armed = had_short && (ms - short_t < 1000);
        had_short = 0;
    }
    if (bz.down && !long_done && ms - press_t >= 2000) {
        long_done = 1; go_long = 1;
    }
    if (bz.released && !long_done && ms - press_t < 600) go_short = 1;

    if (state == RUN) {
        if (go_short) { had_short = 1; short_t = ms; }
        if (go_long && erase_armed) {
            cal_clear_ram();
            cal_save();
            beep(3, 150);
            flash_until = ms + 900;
        } else if (go_long) {
            measure_start(CAL_1);
        }
        if (bm.pressed) {
            mode ^= 1;
            accel_angles(ang);
            level = 0;
            beep(mode ? 2 : 1, 100);
        }
    } else if (state == CAL_WAIT && go_short) {
        measure_start(CAL_2);
    }
}

static void cal_task(void)
{
    static float first[2];
    float second[2], o0, o1;
    int r;

    if (state == CAL_1) {
        r = measure_step(first);
        if (r < 0) cancel_cal();
        else if (r > 0) { state = CAL_WAIT; state_t = ms; beep(1, 150); }
    } else if (state == CAL_WAIT) {
        if (ms - state_t > 30000) cancel_cal();
    } else if (state == CAL_2) {
        r = measure_step(second);
        if (r < 0) cancel_cal();
        else if (r > 0) {
            o0 = (first[0] + second[0]) / 2.0f;
            o1 = (first[1] + second[1]) / 2.0f;
            if (fabsf(o0) > 20 || fabsf(o1) > 20) { cancel_cal(); return; }
            cal.off[mode][0] = o0;
            cal.off[mode][1] = o1;
            cal_save();
            state = RUN;
            beep(1, 800);
            flash_until = ms + 900;
        }
    }
}

static uint16_t blink(float a, uint16_t pos, uint16_t neg)
{
    float v = fabsf(a);
    uint32_t half;
    if (v < 1.0f) return 0;
    half = (v < 5.0f) ? 400 : (v < 15.0f) ? 175 : 60;
    if ((ms / half) & 1) return 0;
    return (a > 0) ? pos : neg;
}

static void display_task(void)
{
    float r, p;

    if (ms < flash_until) {                    /* 3 flashes */
        leds_write(((flash_until - ms) / 150) & 1 ? LEDS_ALL : 0);
        return;
    }
    if (state == CAL_1 || state == CAL_2) { leds_write(0); return; }
    if (state == CAL_WAIT) {
        leds_write((ms / 250) & 1 ? LEDS_ALL : 0);
        return;
    }

    r = ang[0] - cal.off[mode][0];
    p = ang[1] - cal.off[mode][1];

    if (!level && fabsf(r) < 1.0f && fabsf(p) < 1.0f) {
        level = 1;
        beep(2, 80);
    } else if (level && (fabsf(r) > 1.5f || fabsf(p) > 1.5f)) {
        level = 0;
    }

    if (level) leds_write(LEDS_ALL);
    else leds_write(blink(r, GPIO_PIN_9, GPIO_PIN_8) |
                    blink(p, GPIO_PIN_4, GPIO_PIN_5));
}

static void sensor_fault(void)
{
    state = RUN;
    do {
        leds_write(LEDS_ALL);
        beep(3, 80);
        while (beep_left) { beep_task(); fwdgt_counter_reload(); }
        leds_write(0);
        delay_ms(400);
        fwdgt_counter_reload();
    } while (!mpu_setup() || !mpu_sample());
    accel_angles(ang);
    level = 0;
}

int main(void)
{
    static const uint16_t order[4] = { GPIO_PIN_4, GPIO_PIN_9, GPIO_PIN_5, GPIO_PIN_8 };
    uint32_t next;
    uint8_t errors = 0;
    int i, ok;

    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000);
    gpio_setup();

    beep(1, 80);                               /* lamp + buzzer test */
    for (i = 0; i < 4; i++) {
        leds_write(order[i]);
        for (next = ms; ms - next < 150; ) beep_task();
    }
    leds_write(0);

    cal_load();
    ok = mpu_setup();
    if (ok) {
        delay_ms(500);
        gyro_calibrate();
    }

    /* watchdog ~1 s */
    rcu_osci_on(RCU_IRC40K);
    rcu_osci_stab_wait(RCU_IRC40K);
    fwdgt_write_enable();
    fwdgt_config(625, FWDGT_PSC_DIV64);
    fwdgt_enable();

    if (!ok || !mpu_sample()) sensor_fault();
    accel_angles(ang);

    next = ms;
    while (1) {
        beep_task();
        if (ms - next < 10) continue;
        next += 10;
        if (ms - next > 100) next = ms;
        fwdgt_counter_reload();

        if (mpu_sample()) {
            errors = 0;
            filter_update();
        } else if (++errors >= 5) {
            errors = 0;
            sensor_fault();
            continue;
        }
        buttons_task();
        cal_task();
        display_task();
    }
}
