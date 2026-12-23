/* STM32F103 Blue Pill - 1-DOF helicopter, bare metal CMSIS.
 *
 * Built from Khalid's working bench firmware. Everything except the controller runs here:
 * MPU6050 driver, gyro calibration, angle conversion, complementary filter with
 * motor-aware fusion, ESC PWM and all safety cut-offs.
 * The Raspberry Pi only computes the SMC: it receives one STATE packet per sample and
 * answers with one COMMAND packet carrying the ESC pulse (protocol: include/protocol.h).
 *
 * Angle convention: 0 deg = arm hanging straight down, 90 deg = horizontal,
 * increasing as the propeller end rises (HELICOPTER_HORIZONTAL, IMU_DIRECTION).
 *
 * Pins
 *   PA0  TIM2_CH1  ESC signal, 50 Hz servo PWM
 *   PA9 / PA10     USART1 TX / RX to the Pi (Pi pin 10 RXD / pin 8 TXD), 115200 8N1
 *   PB12 / PB13    MPU6050 SCL / SDA (software I2C, open drain), AD0 to GND
 *   PB2            indicator: on while armed
 *   PC13           on-board LED: slow blink disarmed, fast arming, solid armed, very fast fault
 *
 * Safety (independent of the Pi, all latched until the Pi sends CLEAR_FAULT):
 *   arming      ESC held at idle for ARM_MS before any throttle is accepted
 *   watchdog    no valid COMMAND for WATCHDOG_MS while armed/arming -> idle
 *   angle limit fused angle outside [ANGLE_LIMIT_MIN_DEG, ANGLE_LIMIT_MAX_DEG] -> idle
 *   IMU         read error, non-finite data or timing error while armed -> idle
 *   throttle    pulse clamped to [ESC_IDLE_US, PWM_MAX_US]
 * Remove the propeller for every first test. Verify angle reference, feedback sign,
 * ESC idle and physical travel limits before use.
 */
#include "stm32f1xx.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "protocol.h"

#define SCL (1U << 12)
#define SDA (1U << 13)
#define MPU_ADDR 0x68U
#define MOTOR_ENABLE 1        /* 0 = dry run (no pulses at all); 1 = drive the ESC. */
#define ESC_IDLE_US 1000U
#define PWM_MIN_US 1080       /* first spin; the Pi maps u = 0 here (esc.us_min) */
#define PWM_MAX_US 1350       /* hard ceiling enforced here; the Pi maps u = 1 here (esc.us_max) */
#define SAMPLE_HZ 100U
#define GYRO_FILTER_TAU 0.03f /* seconds; start with mild smoothing */
#define GYRO_CAL_SAMPLES 500U
#define UART_BAUD 115200U
#define ANGLE_OFFSET 17.0f    /* RAW fused IMU angle at horizontal; use 0 if raw angle is 0. */
#define HELICOPTER_HORIZONTAL 90.0f
#define IMU_DIRECTION -1.0f   /* CCW positive for the reported mounting; +20 tilt maps to 70 deg. */
#define RAD_TO_DEG 57.2957795f
#define G 9.80665f
#define ACCEL_CONFIG_VALUE 0x10U  /* AFS_SEL=2: +/-8g */
#define ACCEL_LSB_PER_G 4096.0f   /* Must match ACCEL_CONFIG_VALUE */
#define ACCEL_NEAR_RAIL 32700     /* Counts; near either signed 16-bit rail */
#define USE_MOTOR_AWARE_FILTER 1  /* gyro-only while the motor is above idle */
#define GRAVITY_ERROR_FULL_TRUST 0.3f  /* m/s^2; provisional threshold */
#define GRAVITY_ERROR_NO_TRUST 1.5f    /* m/s^2; provisional threshold */

/* Pi link and safety */
#define ARM_MS 2000U
#define WATCHDOG_MS 100U
#define ANGLE_LIMIT_MIN_DEG 20.0f   /* set just inside the mechanical stops */
#define ANGLE_LIMIT_MAX_DEG 160.0f
#define ANGLE_LIMIT_TICKS 5U        /* 50 ms outside before it trips */
#define IMU_LOST_TICKS 2U           /* 20 ms of failed reads while armed -> cut */

volatile int imu_status = 0;      /* 2 = calibrated and running; negative = error */
volatile uint8_t device_id = 0;
volatile uint32_t sample_count = 0;
volatile float ax, ay, az, gx, gy, gz;
volatile float angle_acc, angle_gyro, angle, angle_relative;
volatile float imu_inclination; /* IMU tilt relative to horizontal, before direction conversion. */
volatile float angular_velocity, angular_acceleration, acceleration_magnitude, dt;
volatile float angular_velocity_raw; /* CCW-corrected, before extra software filter */
volatile uint8_t accel_config_readback = 0;
volatile int16_t accel_raw_x, accel_raw_y, accel_raw_z;
volatile uint8_t accel_near_limit;
volatile uint32_t accel_clip_count;
volatile float gravity_error, accel_trust;
volatile float fusion_trust = 1.0f;
volatile float gyro_only_seconds = 0.0f;
volatile uint8_t gyro_only_active = 0;
volatile float angle_acc_helicopter;
volatile float accel_peak_x, accel_peak_y, accel_peak_z;
static float bias_x, bias_y, bias_z, initial_angle, prev_rate;

/* Live Expressions */
volatile uint16_t pwm_value = ESC_IDLE_US;   /* last pulse requested by the Pi */
volatile uint16_t pwm_applied = 0;           /* actual pulse; 0 = no pulses */
volatile bool armed, arming, fault_watchdog, fault_angle, imu_ok;
volatile uint32_t uart_tx_frames, uart_tx_dropped, uart_rx_frames, uart_rx_errors, uart_rx_overflow;

static bool pwm_ready = false;
static uint32_t arming_start_ms, last_cmd_ms, now_ms;
static uint64_t t_us_acc;
static uint16_t state_seq, last_cmd_seq;
static uint8_t angle_out_ticks, imu_bad_ticks;

static bool DWT_Init(void);
static void delay_ms(uint32_t ms);
static void delay_us(uint32_t us);
static bool MPU6050_Init(void);
static bool MPU6050_Read(void);
static bool MPU6050_Calibrate(void);
static void IMU_Calculate(float t);
static float wrap(float a);
static void GPIO_Init(void);
static bool TIM2_PWM_Init(void);
static void PWM_Write(uint16_t pulse);
static bool USART1_Init(void);
static void Link_Poll(void);
static void Link_SendState(void);
static void disarm(void);
static void led_update(void);

int main(void)
{
    GPIO_Init();
    if (!DWT_Init()) { imu_status = -4; while (1) {} }
    if (!USART1_Init()) { imu_status = -6; while (1) {} }
    if (!TIM2_PWM_Init()) { imu_status = -4; while (1) {} }   /* ESC sees idle from here on */
    if (MPU6050_Init()) {
        delay_ms(1000);
        imu_status = 1;
        if (MPU6050_Calibrate()) { imu_status = 2; imu_ok = true; }
        else imu_status = -2;
    } else {
        imu_status = -1;
    }
    const uint32_t sample_period = SystemCoreClock / SAMPLE_HZ;
    const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    uint32_t prev = DWT->CYCCNT;
    uint32_t retry_ms = 0;
    while (1) {
        Link_Poll();
        uint32_t now = DWT->CYCCNT;
        uint32_t elapsed = now - prev;
        if (elapsed < sample_period) continue;
        prev = now;
        t_us_acc += elapsed / cycles_per_us;
        now_ms = (uint32_t)(t_us_acc / 1000U);
        dt = (float)elapsed / (float)SystemCoreClock;

        /* ---- IMU: read, filter, sanity */
        bool good = false;
        if (imu_status == 2 && dt > 0.0f && dt <= 0.05f && MPU6050_Read()) {
            IMU_Calculate(dt);
            good = isfinite(angle_relative) && isfinite(angular_velocity) && isfinite(angular_acceleration);
        }
        if (good) { imu_bad_ticks = 0; imu_ok = true; }
        else {
            if (imu_bad_ticks < 255U) ++imu_bad_ticks;
            imu_ok = false;
            if (imu_status != 2 && now_ms - retry_ms > 500U && !armed && !arming) {  /* recover */
                retry_ms = now_ms;
                if (MPU6050_Init() && MPU6050_Calibrate()) imu_status = 2;
            }
        }
        ++sample_count;

        /* ---- safety */
        if ((armed || arming) && now_ms - last_cmd_ms > WATCHDOG_MS) { fault_watchdog = true; disarm(); }
        if ((armed || arming) && imu_bad_ticks > IMU_LOST_TICKS) { fault_angle = true; disarm(); }
        if (good) {
            bool out = angle_relative < ANGLE_LIMIT_MIN_DEG || angle_relative > ANGLE_LIMIT_MAX_DEG;
            angle_out_ticks = out ? (angle_out_ticks < 255U ? angle_out_ticks + 1U : 255U) : 0U;
            if (armed && angle_out_ticks > ANGLE_LIMIT_TICKS) { fault_angle = true; disarm(); }
        }
        if (arming && now_ms - arming_start_ms >= ARM_MS) { armed = true; arming = false; }

        /* ---- actuator: the Pi's pulse only while armed, clamped */
        uint16_t pulse = ESC_IDLE_US;
        if (armed) {
            pulse = pwm_value;
            if (pulse < ESC_IDLE_US) pulse = ESC_IDLE_US;
            if (pulse > PWM_MAX_US) pulse = PWM_MAX_US;
        }
        PWM_Write(pulse);
        if (armed) GPIOB->BSRR = 1U << 2; else GPIOB->BRR = 1U << 2;
        led_update();

        Link_SendState();
    }
}

static void disarm(void)
{
    armed = arming = false;
    pwm_value = ESC_IDLE_US;
    PWM_Write(ESC_IDLE_US);
    GPIOB->BRR = 1U << 2;
}

static void led_update(void)
{
    uint32_t period = (fault_watchdog || fault_angle) ? 100U : arming ? 250U : armed ? 0U : 1000U;
    bool on = period == 0U ? true : ((now_ms / (period / 2U)) & 1U);
    if (on) GPIOC->BRR = 1U << 13; else GPIOC->BSRR = 1U << 13;   /* PC13 LED is active low */
}

/* PA0 ESC (held low until TIM2 takes it over), PB2 armed indicator, PC13 on-board LED. */
static void GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN;
    GPIOA->BRR = 1U;                          /* PA0 low: no pulses during early startup */
    GPIOA->CRL = (GPIOA->CRL & ~0xFU) | 0x2U; /* PA0 push-pull 2 MHz */
    GPIOB->BRR = 1U << 2;
    GPIOB->CRL = (GPIOB->CRL & ~(0xFU << 8)) | (2U << 8);
    GPIOC->BSRR = 1U << 13;                   /* LED off */
    GPIOC->CRH = (GPIOC->CRH & ~(0xFU << 20)) | (2U << 20);   /* PC13 push-pull 2 MHz */
}

/* ------------------------------------------------------------------ Pi link (USART1) */
#define RX_BUF 128U
#define TX_BUF 64U
static volatile uint8_t rx_ring[RX_BUF];
static volatile uint8_t rx_head, rx_tail;
static volatile uint8_t tx_buf[TX_BUF];
static volatile uint8_t tx_len, tx_pos;
static uint8_t frame[32];
static unsigned frame_len;

static bool USART1_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;
    GPIOA->BSRR = 1U << 10;
    GPIOA->CRH = (GPIOA->CRH & ~0xFF0U) | 0x8A0U;   /* PA9 AF push-pull, PA10 input pull-up */
    unsigned ppre2 = (RCC->CFGR >> 11) & 7U;
    uint32_t pclk2 = SystemCoreClock;
    if (ppre2 >= 4U) pclk2 >>= (ppre2 - 3U);
    uint32_t brr = (pclk2 + UART_BAUD / 2U) / UART_BAUD;
    if (brr < 16U || brr > 0xFFFFU) return false;
    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;
    USART1->BRR = brr;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART1_IRQn, 1);
    NVIC_EnableIRQ(USART1_IRQn);
    return true;
}

/* RX into a ring buffer so bytes are not lost during the ~1.5 ms software-I2C read.
   TX from a frame buffer on TXE, so sending never blocks the sample loop. */
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        uint8_t c = (uint8_t)USART1->DR;   /* SR then DR clears the error flags */
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) ++uart_rx_errors;
        else {
            uint8_t n = (uint8_t)((rx_head + 1U) % RX_BUF);
            if (n != rx_tail) { rx_ring[rx_head] = c; rx_head = n; }
            else ++uart_rx_overflow;
        }
    }
    if ((USART1->CR1 & USART_CR1_TXEIE) && (sr & USART_SR_TXE)) {
        if (tx_pos < tx_len) USART1->DR = tx_buf[tx_pos++];
        if (tx_pos >= tx_len) { USART1->CR1 &= ~USART_CR1_TXEIE; ++uart_tx_frames; }
    }
}

static void handle_command(const CommandMsg *c)
{
    last_cmd_ms = now_ms;
    last_cmd_seq = c->seq;
    if (c->flags & CF_CLEAR_FAULT) fault_watchdog = fault_angle = false;
    if (!(c->flags & CF_ARM) || fault_watchdog || fault_angle) { disarm(); return; }
    if (!armed) {
        if (!arming) {
            if (!imu_ok) return;                 /* never start arming without a good angle */
            arming = true; arming_start_ms = now_ms;
        }
        pwm_value = ESC_IDLE_US;
        return;
    }
    pwm_value = c->esc_us;
}

static void Link_Poll(void)
{
    while (rx_tail != rx_head) {
        uint8_t b = rx_ring[rx_tail];
        rx_tail = (uint8_t)((rx_tail + 1U) % RX_BUF);
        if (b != 0U) {
            if (frame_len < sizeof frame) frame[frame_len++] = b; else frame_len = sizeof frame + 1U;
            continue;
        }
        if (frame_len > 0U && frame_len <= sizeof frame) {
            uint8_t raw[sizeof frame];
            size_t n = cobs_decode(frame, frame_len, raw);
            if (n == sizeof(CommandMsg) + 2U) {
                uint16_t crc = (uint16_t)(raw[n - 2] | (raw[n - 1] << 8));
                if (crc == crc16_ccitt(raw, n - 2) && raw[0] == MSG_COMMAND) {
                    CommandMsg c;
                    memcpy(&c, raw, sizeof c);
                    ++uart_rx_frames;
                    handle_command(&c);
                }
            }
        }
        frame_len = 0U;
    }
}

static int16_t clamp16(float v)
{
    if (!isfinite(v)) return 0;
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)(v + (v < 0.0f ? -0.5f : 0.5f));
}

static void Link_SendState(void)
{
    if (USART1->CR1 & USART_CR1_TXEIE) { ++uart_tx_dropped; return; }   /* previous frame still going */
    StateMsg m;
    m.type = MSG_STATE;
    m.seq = ++state_seq;
    m.t_us = (uint32_t)t_us_acc;
    m.pot_raw = 0U;   /* unused */
    m.accel[0] = clamp16(angle_relative * 100.0f);
    m.accel[1] = clamp16(angle_acc_helicopter * 100.0f);
    m.accel[2] = clamp16(angular_acceleration * 10.0f);
    m.gyro[0] = clamp16(angular_velocity * 100.0f);
    m.gyro[1] = clamp16(fusion_trust * 1000.0f);
    m.gyro[2] = clamp16((float)accel_clip_count);
    m.esc_us = pwm_applied;
    m.flags = (uint8_t)((armed ? SF_ARMED : 0U) | (arming ? SF_ARMING : 0U) | (fault_watchdog ? SF_WATCHDOG : 0U) |
                        (fault_angle ? SF_ANGLE_LIMIT : 0U) | (imu_ok ? SF_IMU_OK : 0U) |
                        (gyro_only_active ? SF_GYRO_ONLY : 0U));
    m.cmd_seq_echo = last_cmd_seq;
    uint8_t raw[sizeof(StateMsg) + 2U];
    memcpy(raw, &m, sizeof m);
    uint16_t crc = crc16_ccitt(raw, sizeof m);
    raw[sizeof m] = (uint8_t)(crc & 0xFFU);
    raw[sizeof m + 1U] = (uint8_t)(crc >> 8);
    uint8_t enc[sizeof raw + 3U];
    size_t n = cobs_encode(raw, sizeof raw, enc);
    enc[n++] = 0U;
    for (size_t i = 0; i < n; ++i) tx_buf[i] = enc[i];
    tx_len = (uint8_t)n;
    tx_pos = 0U;
    USART1->CR1 |= USART_CR1_TXEIE;
}

/* ------------------------------------------------------------------ ESC PWM, TIM2_CH1 on PA0, 50 Hz */
static bool TIM2_PWM_Init(void)
{
    unsigned ppre = (RCC->CFGR >> 8) & 7U;
    uint32_t timer_clk = SystemCoreClock;
    if (ppre >= 4U) timer_clk >>= (ppre - 4U);
    if (timer_clk < 1000000U || timer_clk % 1000000U) return false;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->CR1 = 0;
    TIM2->CCER = 0;
    TIM2->PSC = timer_clk / 1000000U - 1U;
    TIM2->ARR = 20000U - 1U;
    TIM2->CCR1 = MOTOR_ENABLE ? ESC_IDLE_US : 0U;
    TIM2->CCMR1 = TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE;
    TIM2->CR1 = TIM_CR1_ARPE;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CCER = TIM_CCER_CC1E;
    GPIOA->CRL = (GPIOA->CRL & ~0xFU) | 0xAU;   /* PA0 AF push-pull */
    TIM2->CR1 |= TIM_CR1_CEN;
    pwm_ready = true;
    pwm_applied = MOTOR_ENABLE ? ESC_IDLE_US : 0U;
    return true;
}

static void PWM_Write(uint16_t pulse)
{
    if (pwm_ready) {
        TIM2->CCR1 = MOTOR_ENABLE ? pulse : 0U;
        pwm_applied = MOTOR_ENABLE ? pulse : 0U;
    }
}

static bool DWT_Init(void)
{
    SystemCoreClockUpdate();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    uint32_t start = DWT->CYCCNT;
    for (volatile unsigned i = 0; i < 100; ++i) __NOP();
    return DWT->CYCCNT != start;
}
static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000U);
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {}
}
static void delay_ms(uint32_t ms)
{
    while (ms--) delay_us(1000);
}

/* ------------------------------------------------------------------ software I2C, PB12 SCL / PB13 SDA */
static void i2c_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    GPIOB->BSRR = SCL | SDA;
    GPIOB->CRH = (GPIOB->CRH & ~0x00FF0000U) | 0x00660000U;
}
static void scl_low(void) { GPIOB->BRR = SCL; }
static void sda_low(void) { GPIOB->BRR = SDA; }
static void sda_release(void) { GPIOB->BSRR = SDA; }
static bool scl_release(void)
{
    GPIOB->BSRR = SCL;
    uint32_t start = DWT->CYCCNT;
    while (!(GPIOB->IDR & SCL)) {
        if ((uint32_t)(DWT->CYCCNT - start) >= SystemCoreClock / 1000U) return false;
    }
    return true;
}
static bool i2c_start(void)
{
    sda_release(); delay_us(5);
    if (!scl_release()) return false;
    delay_us(5);
    if (!(GPIOB->IDR & SDA)) return false;
    sda_low(); delay_us(5); scl_low();
    return true;
}
static bool i2c_stop(void)
{
    scl_low(); sda_low(); delay_us(5);
    bool ok = scl_release(); delay_us(5);
    sda_release(); delay_us(5);
    return ok && (GPIOB->IDR & SDA);
}
static bool i2c_write(uint8_t data)
{
    for (unsigned i = 0; i < 8; ++i) {
        scl_low();
        if (data & 0x80U) sda_release(); else sda_low();
        delay_us(5);
        if (!scl_release()) return false;
        delay_us(5); scl_low(); data <<= 1;
    }
    sda_release(); delay_us(5);
    if (!scl_release()) return false;
    delay_us(5);
    bool ack = !(GPIOB->IDR & SDA);
    scl_low(); delay_us(1);
    return ack;
}
static bool i2c_read(uint8_t *data, bool ack)
{
    *data = 0; sda_release();
    for (unsigned i = 0; i < 8; ++i) {
        scl_low(); delay_us(5);
        if (!scl_release()) return false;
        delay_us(5);
        *data = (uint8_t)((*data << 1) | ((GPIOB->IDR & SDA) ? 1U : 0U));
        scl_low();
    }
    if (ack) sda_low(); else sda_release();
    delay_us(5);
    if (!scl_release()) return false;
    delay_us(5); scl_low(); delay_us(1); sda_release();
    return true;
}
static bool mpu_write(uint8_t reg, uint8_t value)
{
    bool ok = i2c_start() && i2c_write(MPU_ADDR << 1) && i2c_write(reg) && i2c_write(value);
    bool stop = i2c_stop();
    return ok && stop;
}
static bool mpu_read(uint8_t reg, uint8_t *data, unsigned len)
{
    if (!len) return false;
    if (!(i2c_start() && i2c_write(MPU_ADDR << 1) && i2c_write(reg) &&
          i2c_start() && i2c_write((MPU_ADDR << 1) | 1U))) {
        i2c_stop(); return false;
    }
    for (unsigned i = 0; i < len; ++i) {
        if (!i2c_read(&data[i], i + 1U < len)) { i2c_stop(); return false; }
    }
    return i2c_stop();
}
static bool MPU6050_Init(void)
{
    uint8_t id;
    i2c_init(); delay_ms(100);
    if (!mpu_read(0x75, &id, 1)) return false;
    device_id = id;
    if (id != 0x68U || !mpu_write(0x6B, 0x80)) return false;
    delay_ms(100);
    if (!mpu_write(0x6B, 0x01)) return false;
    delay_ms(100);
    if (!(mpu_write(0x6C, 0) && mpu_write(0x1A, 4) && mpu_write(0x19, 4) &&
          mpu_write(0x1B, 0) && mpu_write(0x1C, ACCEL_CONFIG_VALUE))) return false;
    delay_ms(100);
    uint8_t config;
    if (!mpu_read(0x1C, &config, 1)) return false;
    accel_config_readback = config;
    if ((config & 0xF8U) != ACCEL_CONFIG_VALUE) return false;
    return true;
}
static int16_t raw16(const uint8_t *b)
{
    return (int16_t)(((uint16_t)b[0] << 8) | b[1]);
}
static bool near_rail(int16_t raw)
{
    return raw >= ACCEL_NEAR_RAIL || raw <= -ACCEL_NEAR_RAIL;
}
static void accel_diagnostics(void)
{
    acceleration_magnitude = sqrtf(ax*ax + ay*ay + az*az);
    gravity_error = fabsf(acceleration_magnitude - G);
    accel_near_limit = near_rail(accel_raw_x) || near_rail(accel_raw_y) || near_rail(accel_raw_z);
    if (accel_near_limit && accel_clip_count < UINT32_MAX) ++accel_clip_count;
    if (fabsf(ax) > accel_peak_x) accel_peak_x = fabsf(ax);
    if (fabsf(ay) > accel_peak_y) accel_peak_y = fabsf(ay);
    if (fabsf(az) > accel_peak_z) accel_peak_z = fabsf(az);
    if (accel_near_limit || gravity_error >= GRAVITY_ERROR_NO_TRUST)
        accel_trust = 0.0f;
    else if (gravity_error <= GRAVITY_ERROR_FULL_TRUST)
        accel_trust = 1.0f;
    else
        accel_trust = (GRAVITY_ERROR_NO_TRUST - gravity_error) /
                      (GRAVITY_ERROR_NO_TRUST - GRAVITY_ERROR_FULL_TRUST);
}
static bool MPU6050_Read(void)
{
    uint8_t b[14];
    if (!mpu_read(0x3B, b, sizeof b)) return false;
    accel_raw_x = raw16(b);
    accel_raw_y = raw16(b+2);
    accel_raw_z = raw16(b+4);
    ax = accel_raw_x * (G / ACCEL_LSB_PER_G);
    ay = accel_raw_y * (G / ACCEL_LSB_PER_G);
    az = accel_raw_z * (G / ACCEL_LSB_PER_G);
    gx = raw16(b+8) / 131.0f - bias_x;
    gy = raw16(b+10) / 131.0f - bias_y;
    gz = raw16(b+12) / 131.0f - bias_z;
    accel_diagnostics();
    return true;
}
static bool MPU6050_Calibrate(void)
{
    float sx=0, sy=0, sz=0, say=0, saz=0;
    bias_x=bias_y=bias_z=0;
    for (unsigned i=0; i<GYRO_CAL_SAMPLES; ++i) {
        if (!MPU6050_Read()) return false;
        sx+=gx; sy+=gy; sz+=gz; say+=ay; saz+=az;
        delay_ms(10);
    }
    bias_x=sx/GYRO_CAL_SAMPLES; bias_y=sy/GYRO_CAL_SAMPLES; bias_z=sz/GYRO_CAL_SAMPLES;
    /* Initialize the filter at the actual startup inclination, not zero. */
    initial_angle=atan2f(say,saz)*RAD_TO_DEG;
    angle=angle_acc=angle_gyro=initial_angle;
    angle_acc_helicopter=HELICOPTER_HORIZONTAL+IMU_DIRECTION*wrap(angle_acc-ANGLE_OFFSET);
    accel_clip_count=0;
    accel_peak_x=accel_peak_y=accel_peak_z=0.0f;
    imu_inclination=wrap(angle-ANGLE_OFFSET);
    angle_relative=HELICOPTER_HORIZONTAL+IMU_DIRECTION*imu_inclination;
    angular_velocity_raw=angular_velocity=angular_acceleration=prev_rate=0;
    return true;
}
static float wrap(float a)
{
    while (a>180.0f) a-=360.0f;
    while (a< -180.0f) a+=360.0f;
    return a;
}
/* Same filter as the bench firmware: complementary filter in sensor coordinates (0.49 s),
   accelerometer rejected near the ADC rail and ignored while the motor is above idle. */
static void IMU_Calculate(float t)
{
    angle_acc=atan2f(ay,az)*RAD_TO_DEG;
    angle_acc_helicopter=HELICOPTER_HORIZONTAL+IMU_DIRECTION*wrap(angle_acc-ANGLE_OFFSET);
    angular_velocity_raw=IMU_DIRECTION*gx;
    float rate_alpha=GYRO_FILTER_TAU/(GYRO_FILTER_TAU+t);
    angular_velocity=rate_alpha*angular_velocity+(1.0f-rate_alpha)*angular_velocity_raw;
    angle_gyro+=gx*t;
    float predicted=angle+gx*t;
    float alpha=0.49f/(0.49f+t);
    gyro_only_active = (USE_MOTOR_AWARE_FILTER && MOTOR_ENABLE && armed && pwm_applied > ESC_IDLE_US);
    if (gyro_only_active) {
        fusion_trust = 0.0f;
        gyro_only_seconds += t;
    } else {
        fusion_trust = accel_near_limit ? 0.0f : 1.0f;
    }
    angle=predicted+fusion_trust*(1-alpha)*wrap(angle_acc-predicted);
    imu_inclination=wrap(angle-ANGLE_OFFSET);
    angle_relative=HELICOPTER_HORIZONTAL+IMU_DIRECTION*imu_inclination;
    float beta=0.05f/(0.05f+t);
    angular_acceleration=beta*angular_acceleration+(1-beta)*(angular_velocity-prev_rate)/t;
    prev_rate=angular_velocity;
}
