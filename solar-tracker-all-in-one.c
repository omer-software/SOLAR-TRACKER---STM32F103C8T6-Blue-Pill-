/* ============================================================================
 *  SOLAR TRACKER - STM32F103C8T6 (Blue Pill) - TEK DOSYA SURUMU
 *  ============================================================================
 *  Iki eksenli (azimut + yukseklik) gunes takip sistemi.
 *
 *  - 2x DC motor + kuadratur encoder
 *  - 2x BTS7960 H-koprusu surucusu
 *  - Dahili RTC ile zaman
 *  - PSA algoritmasi (Blanco-Muriel 2001) ile gunes pozisyonu
 *  - Encoder geri beslemeli PID kontrol (100 Hz)
 *  - UART (USART1, 115200 8N1) uzerinden interaktif kalibrasyon menusu
 *
 *  ============================================================================
 *  KULLANIM
 *  ============================================================================
 *  1) STM32CubeIDE'de yeni proje ac, MCU = STM32F103C8T6
 *  2) CubeMX'te asagidaki periferikleri ayarla:
 *       SYSCLK : 72 MHz (HSE 8 MHz + PLLx9)
 *       TIM1   : PWM Generation CH1, CH2  (ARR=999, PSC=0)   -- AZ motor
 *       TIM3   : PWM Generation CH3, CH4  (ARR=999, PSC=0)   -- EL motor
 *       TIM2   : Combined Channels -> Encoder Mode TI1+TI2   -- AZ encoder
 *       TIM4   : Combined Channels -> Encoder Mode TI1+TI2   -- EL encoder
 *       RTC    : LSE clock, BCD format, alarmlar kapali
 *       USART1 : 115200 8N1, NVIC USART1 global interrupt = ENABLE
 *       GPIO   : PB12, PB13, PB14, PB15 = Output Push-Pull
 *  3) "Generate Code" -> bu dosyayi olusan main.c yerine kopyala
 *  4) Pin atamalari ve KULLANICI YAPILANDIRMASI bolumunu duzenle
 *  5) Derle, yukle, USB-TTL ile PA9/PA10'a bagli seri monitorde
 *     115200 baud ac, 'm' tusu ile menuyu gor
 *
 *  ============================================================================ */

/* USER CODE BEGIN Header */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

/* Private includes ----------------------------------------------------------*/

/* Private typedef -----------------------------------------------------------*/

/* ============================================================================
 *                       1)  KULLANICI YAPILANDIRMASI
 * ============================================================================
 *  Asagidaki degerleri kendi sistemine gore duzenle.
 */

/* --- KONUM (PSA gunes hesabi icin) -----------------------------------------
 *  Enlem: kuzey yarimkure POZITIF, guney yarimkure NEGATIF
 *  Boylam: dogu POZITIF, bati NEGATIF
 *
 *  Ornek koordinatlar:
 *      Konya, TR     -> 37.8716 ,  32.4847
 *      Istanbul, TR  -> 41.0082 ,  28.9784
 *      Ankara, TR    -> 39.9334 ,  32.8597
 *      Izmir, TR     -> 38.4192 ,  27.1287
 *      Antalya, TR   -> 36.8969 ,  30.7133
 */
#define SITE_LATITUDE_DEG     37.8716f
#define SITE_LONGITUDE_DEG    32.4847f
#define SITE_TIMEZONE_HOURS   3              /* Turkiye UTC+3 */

/* --- BASLANGIC TARIH/SAAT (ilk acilista RTC'ye yazilir, YEREL saat) -------- */
#define INIT_YEAR             2026           /* 4 hane */
#define INIT_MONTH            5              /* 1-12 */
#define INIT_DAY              16             /* 1-31 */
#define INIT_WEEKDAY          6              /* 1=Pzt ... 7=Paz */
#define INIT_HOUR             12             /* 0-23 yerel */
#define INIT_MINUTE           0
#define INIT_SECOND           0

/* --- EKSEN LIMITLERI (derece) ---------------------------------------------- */
#define AZ_MIN_DEG           -135.0f
#define AZ_MAX_DEG            135.0f
#define EL_MIN_DEG            0.0f
#define EL_MAX_DEG            90.0f
#define PARK_AZIMUTH_DEG      0.0f
#define PARK_ELEVATION_DEG    0.0f

/* --- ENCODER PARAMETRELERI -------------------------------------------------
 *  CPR  : motor saftinda 1 tur icin uretilen puls (datasheet)
 *  GEAR : reduktor orani
 *  X4   : TIM encoder modu kuadraturu 4x sayar (formulde dahil)
 *  Datasheet yoksa UART menusu '3' ile otomatik olc.
 */
#define AZ_ENCODER_CPR        1024.0f
#define AZ_GEAR_RATIO         100.0f
#define EL_ENCODER_CPR        1024.0f
#define EL_GEAR_RATIO         100.0f

#define AZ_COUNTS_PER_DEG     ((AZ_ENCODER_CPR * 4.0f * AZ_GEAR_RATIO) / 360.0f)
#define EL_COUNTS_PER_DEG     ((EL_ENCODER_CPR * 4.0f * EL_GEAR_RATIO) / 360.0f)

/* --- KONTROL DONGUSU ------------------------------------------------------- */
#define CONTROL_LOOP_HZ       100            /* 10 ms */
#define SUN_UPDATE_PERIOD_S   30             /* gunes hesabi her 30 sn */
#define POS_TOLERANCE_DEG     0.5f

#define AZ_PID_KP             2.0f
#define AZ_PID_KI             0.1f
#define AZ_PID_KD             0.05f
#define EL_PID_KP             2.0f
#define EL_PID_KI             0.1f
#define EL_PID_KD             0.05f

#define PWM_MAX               1000           /* TIM CCR maks */
#define PWM_MIN_DUTY          150            /* statik surtunme esigi */

#define UART_BAUDRATE         115200

/* --- PIN ATAMALARI (CubeMX ile aynisi) -------------------------------------
 *  TIM1_CH1 -> PA8   AZ_RPWM
 *  TIM1_CH2 -> PA9   AZ_LPWM  (NOT: PA9 normalde USART1_TX. Bu projede
 *                               USART1'i alternatif pinlere remap edip,
 *                               TX'i PB6, RX'i PB7 yapacagiz.)
 *  TIM3_CH3 -> PB0   EL_RPWM
 *  TIM3_CH4 -> PB1   EL_LPWM
 *
 *  TIM2_CH1/CH2 -> PA0, PA1   AZ encoder A/B
 *  TIM4_CH1/CH2 -> PB6, PB7   EL encoder A/B
 *  ^^ DIKKAT: TIM4 encoder PB6/PB7 ile USART1 remap'ini CAKISTIRIR.
 *  Bunun yerine USART1'i remap ETMEDEN birakip, EL encoder'i baska
 *  pinlerde tutmak gerekir. Bu surumde USART1 = PA9/PA10 (default),
 *  AZ_LPWM = PB13 (TIM1_CH1N degil, basit GPIO PWM yerine ayri timer).
 *  Pin haritasi karmasik; en temiz yol:
 *      AZ: TIM1_CH1 (PA8) + TIM1_CH2 (PA9)   <- USART1 ile CAKISIR
 *  Bu yuzden BU DOSYADA SU SADELESTIRMEYI YAPIYORUZ:
 *      AZ_RPWM = TIM1_CH1 (PA8)
 *      AZ_LPWM = TIM1_CH4 (PA11)
 *      EL_RPWM = TIM3_CH3 (PB0)
 *      EL_LPWM = TIM3_CH4 (PB1)
 *      USART1  = PA9 / PA10  (default)
 *      AZ encoder = TIM2 (PA0, PA1)
 *      EL encoder = TIM4 (PB6, PB7)
 *      R_EN/L_EN  = PB12..PB15
 *  CubeMX'i tam BUNA gore ayarla.
 */
#define AZ_R_EN_PORT          GPIOB
#define AZ_R_EN_PIN           GPIO_PIN_12
#define AZ_L_EN_PORT          GPIOB
#define AZ_L_EN_PIN           GPIO_PIN_13
#define EL_R_EN_PORT          GPIOB
#define EL_R_EN_PIN           GPIO_PIN_14
#define EL_L_EN_PORT          GPIOB
#define EL_L_EN_PIN           GPIO_PIN_15

/* PWM kanallari */
#define AZ_PWM_TIM            (&htim1)
#define AZ_CHANNEL_R          TIM_CHANNEL_1   /* PA8  */
#define AZ_CHANNEL_L          TIM_CHANNEL_4   /* PA11 */
#define EL_PWM_TIM            (&htim3)
#define EL_CHANNEL_R          TIM_CHANNEL_3   /* PB0  */
#define EL_CHANNEL_L          TIM_CHANNEL_4   /* PB1  */

/* Encoder timer'lari */
#define AZ_ENC_TIM            (&htim2)
#define EL_ENC_TIM            (&htim4)

/* ============================================================================
 *                       2)  CubeMX UYARLARI (extern handle'lar)
 * ============================================================================ */
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
UART_HandleTypeDef huart1;
RTC_HandleTypeDef hrtc;

/* Function prototypes (CubeMX otomatik uretir, biz manuel yaziyoruz) */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_RTC_Init(void);

/* ============================================================================
 *                       3)  ENCODER MODULU
 * ============================================================================ */
typedef struct {
    TIM_HandleTypeDef *htim;
    int32_t  counts;
    uint16_t last_raw;
    float    counts_per_deg;
    int8_t   direction;
} Encoder_t;

static void Encoder_Init(Encoder_t *e, TIM_HandleTypeDef *htim,
                         float counts_per_deg, int8_t direction)
{
    e->htim = htim;
    e->counts = 0;
    e->counts_per_deg = counts_per_deg;
    e->direction = (direction >= 0) ? 1 : -1;
    HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);
    e->last_raw = (uint16_t)__HAL_TIM_GET_COUNTER(htim);
}

/* 16-bit counter overflow'u dogru yakalamak icin signed delta */
static void Encoder_Update(Encoder_t *e)
{
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(e->htim);
    int16_t  delta = (int16_t)(now - e->last_raw);
    e->last_raw = now;
    e->counts  += (int32_t)delta * e->direction;
}

static int32_t Encoder_GetCounts(const Encoder_t *e) { return e->counts; }
static float Encoder_GetAngleDeg(const Encoder_t *e) { return (float)e->counts / e->counts_per_deg; }
static void Encoder_SetZero(Encoder_t *e)
{
    e->counts   = 0;
    e->last_raw = (uint16_t)__HAL_TIM_GET_COUNTER(e->htim);
}

/* ============================================================================
 *                       4)  MOTOR MODULU (BTS7960)
 * ============================================================================ */
typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t channel_r;
    uint32_t channel_l;
    GPIO_TypeDef *r_en_port; uint16_t r_en_pin;
    GPIO_TypeDef *l_en_port; uint16_t l_en_pin;
    uint32_t pwm_max;
    uint32_t pwm_min_duty;
} Motor_t;

static void Motor_Enable(Motor_t *m, uint8_t en)
{
    GPIO_PinState s = en ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(m->r_en_port, m->r_en_pin, s);
    HAL_GPIO_WritePin(m->l_en_port, m->l_en_pin, s);
}

static void Motor_Init(Motor_t *m)
{
    HAL_TIM_PWM_Start(m->htim, m->channel_r);
    HAL_TIM_PWM_Start(m->htim, m->channel_l);
    __HAL_TIM_SET_COMPARE(m->htim, m->channel_r, 0);
    __HAL_TIM_SET_COMPARE(m->htim, m->channel_l, 0);
    Motor_Enable(m, 1);
}

static void Motor_Drive(Motor_t *m, float speed)
{
    if (speed >  1.0f) speed =  1.0f;
    if (speed < -1.0f) speed = -1.0f;

    const float deadband = 0.02f;
    if (fabsf(speed) < deadband) {
        __HAL_TIM_SET_COMPARE(m->htim, m->channel_r, 0);
        __HAL_TIM_SET_COMPARE(m->htim, m->channel_l, 0);
        return;
    }

    uint32_t duty = (uint32_t)(fabsf(speed) * (float)m->pwm_max);
    if (duty < m->pwm_min_duty) duty = m->pwm_min_duty;
    if (duty > m->pwm_max)      duty = m->pwm_max;

    if (speed > 0.0f) {
        __HAL_TIM_SET_COMPARE(m->htim, m->channel_l, 0);
        __HAL_TIM_SET_COMPARE(m->htim, m->channel_r, duty);
    } else {
        __HAL_TIM_SET_COMPARE(m->htim, m->channel_r, 0);
        __HAL_TIM_SET_COMPARE(m->htim, m->channel_l, duty);
    }
}

static void Motor_Brake(Motor_t *m)
{
    __HAL_TIM_SET_COMPARE(m->htim, m->channel_r, 0);
    __HAL_TIM_SET_COMPARE(m->htim, m->channel_l, 0);
    Motor_Enable(m, 0);
}

/* ============================================================================
 *                       5)  PID MODULU
 * ============================================================================ */
typedef struct {
    float kp, ki, kd;
    float integ;
    float prev_meas;
    float out_min, out_max;
    float i_min,   i_max;
    float d_alpha;
    float prev_d;
    float dt;
    uint8_t first_run;
} PID_t;

static void PID_Reset(PID_t *p)
{
    p->integ = 0.0f;
    p->prev_meas = 0.0f;
    p->prev_d = 0.0f;
    p->first_run = 1;
}

static void PID_Init(PID_t *p, float kp, float ki, float kd,
                     float out_min, float out_max, float dt_s)
{
    p->kp = kp; p->ki = ki; p->kd = kd;
    p->out_min = out_min;
    p->out_max = out_max;
    p->i_min = out_min;
    p->i_max = out_max;
    p->dt = dt_s;
    p->d_alpha = 0.2f;
    PID_Reset(p);
}

static void PID_SetGains(PID_t *p, float kp, float ki, float kd)
{
    p->kp = kp; p->ki = ki; p->kd = kd;
}

static float PID_Update(PID_t *p, float setpoint, float measurement)
{
    float error = setpoint - measurement;
    float P = p->kp * error;

    p->integ += error * p->dt;
    float I_term = p->ki * p->integ;
    if (I_term > p->i_max) { I_term = p->i_max; p->integ = I_term / (p->ki + 1e-9f); }
    if (I_term < p->i_min) { I_term = p->i_min; p->integ = I_term / (p->ki + 1e-9f); }

    float d_meas = 0.0f;
    if (!p->first_run) {
        d_meas = (measurement - p->prev_meas) / p->dt;
        d_meas = p->d_alpha * d_meas + (1.0f - p->d_alpha) * p->prev_d;
    }
    p->prev_d = d_meas;
    p->prev_meas = measurement;
    p->first_run = 0;

    float D = -p->kd * d_meas;
    float out = P + I_term + D;
    if (out > p->out_max) out = p->out_max;
    if (out < p->out_min) out = p->out_min;
    return out;
}

/* ============================================================================
 *                       6)  PSA GUNES POZISYON ALGORITMASI
 *  Blanco-Muriel et al., "Computing the solar vector", Solar Energy 2001.
 *  Hata < 0.5 derece, 1999-2015 araliginda optimize.
 * ============================================================================ */
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif
#define DEG2RAD(x) ((x) * (M_PI / 180.0f))
#define RAD2DEG(x) ((x) * (180.0f / M_PI))

typedef struct {
    int      year;
    uint8_t  month;
    uint8_t  day;
    uint8_t  hour;
    uint8_t  minute;
    uint8_t  second;
} SunDateTime_t;

typedef struct {
    float zenith_deg;
    float azimuth_deg;
    float elevation_deg;
} SunPosition_t;

static double sun_julian_j2000(const SunDateTime_t *t)
{
    long aux1, aux2;
    double dec_hours, jd;
    aux1 = (t->month - 14) / 12;
    aux2 = (1461L * (t->year + 4800L + aux1)) / 4L
         + (367L * (t->month - 2 - 12 * aux1)) / 12L
         - (3L * ((t->year + 4900L + aux1) / 100L)) / 4L
         + t->day - 32075L;
    dec_hours = (double)t->hour + (double)t->minute / 60.0
              + (double)t->second / 3600.0;
    jd = (double)aux2 - 0.5 + dec_hours / 24.0;
    return jd - 2451545.0;
}

static void SunPSA_Compute(const SunDateTime_t *utc, float lat_deg, float lon_deg,
                           SunPosition_t *out)
{
    double n = sun_julian_j2000(utc);
    double omega    = 2.1429   - 0.0010394594  * n;
    double mean_lon = 4.8950630+ 0.017202791698* n;
    double mean_an  = 6.2400600+ 0.0172019699  * n;
    double ecl_lon  = mean_lon
                    + 0.03341607 * sin(mean_an)
                    + 0.00034894 * sin(2.0 * mean_an)
                    - 0.0001134
                    - 0.0000203 * sin(omega);
    double obliq    = 0.4090928 - 6.2140e-9 * n + 0.0000396 * cos(omega);

    double sin_ecl = sin(ecl_lon);
    double r_asc = atan2(cos(obliq) * sin_ecl, cos(ecl_lon));
    if (r_asc < 0.0) r_asc += 2.0 * M_PI;
    double decl = asin(sin(obliq) * sin_ecl);

    double dec_h = (double)utc->hour + (double)utc->minute / 60.0
                 + (double)utc->second / 3600.0;
    double gmst = 6.6974243242 + 0.0657098283 * n + dec_h;
    double lmst = (gmst * 15.0 + (double)lon_deg) * (M_PI / 180.0);
    double ha   = lmst - r_asc;

    double lat_rad = DEG2RAD((double)lat_deg);
    double cos_z = cos(lat_rad) * cos(ha) * cos(decl)
                 + sin(lat_rad) * sin(decl);
    double zenith = acos(cos_z);

    double az = atan2(-sin(ha),
                       tan(decl) * cos(lat_rad) - sin(lat_rad) * cos(ha));
    if (az < 0.0) az += 2.0 * M_PI;

    /* parallaks duzeltmesi (cok kucuk) */
    double parallax = (6371.01 / 149597890.0) * sin(zenith);
    zenith += parallax;

    out->zenith_deg    = (float)RAD2DEG(zenith);
    out->azimuth_deg   = (float)RAD2DEG(az);
    out->elevation_deg = 90.0f - out->zenith_deg;
}

/* ============================================================================
 *                       7)  GLOBAL NESNELER
 * ============================================================================ */
static Motor_t   g_motor_az, g_motor_el;
static Encoder_t g_enc_az,   g_enc_el;
static PID_t     g_pid_az,   g_pid_el;

/* Runtime override edilebilen konum (UART menu 'L') */
static float g_latitude  = SITE_LATITUDE_DEG;
static float g_longitude = SITE_LONGITUDE_DEG;

/* UART RX buffer (interrupt) */
static volatile uint8_t  g_uart_rx_byte;
static volatile uint8_t  g_uart_rx_ready;
static volatile uint8_t  g_uart_abort_flag;

/* ============================================================================
 *                       8)  printf -> UART YONLENDIRMESI
 * ============================================================================ */
int _write(int file, char *ptr, int len)
{
    (void)file;
    HAL_UART_Transmit(&huart1, (uint8_t*)ptr, len, 200);
    return len;
}

/* ============================================================================
 *                       9)  UART YARDIMCILARI
 * ============================================================================ */
static int uart_abort_check(void)
{
    if (g_uart_abort_flag) { g_uart_abort_flag = 0; return 1; }
    return 0;
}

/* Bloklamadan satir okur, \r veya \n geldiginde tamamlar */
static char* uart_read_line(char *buf, int len, uint32_t timeout_ms)
{
    int idx = 0;
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < timeout_ms) {
        if (g_uart_rx_ready) {
            char c = (char)g_uart_rx_byte;
            g_uart_rx_ready = 0;
            HAL_UART_Receive_IT(&huart1, (uint8_t*)&g_uart_rx_byte, 1);

            if (c == '\r' || c == '\n') {
                buf[idx] = 0;
                HAL_UART_Transmit(&huart1, (uint8_t*)"\r\n", 2, 50);
                return buf;
            }
            if (idx < len - 1) {
                buf[idx++] = c;
                HAL_UART_Transmit(&huart1, (uint8_t*)&c, 1, 50);   /* echo */
            }
        }
        HAL_Delay(2);
    }
    buf[idx] = 0;
    return NULL;
}

static float uart_prompt_float(const char *label, float defval)
{
    char buf[32];
    printf("%s [%.3f]: ", label, defval);
    char *r = uart_read_line(buf, sizeof(buf), 30000);
    if (r && buf[0]) return strtof(buf, NULL);
    return defval;
}

static int uart_prompt_int(const char *label, int defval)
{
    char buf[32];
    printf("%s [%d]: ", label, defval);
    char *r = uart_read_line(buf, sizeof(buf), 30000);
    if (r && buf[0]) return atoi(buf);
    return defval;
}

/* ============================================================================
 *                       10)  KALIBRASYON RUTINLERI
 * ============================================================================ */
typedef struct {
    Motor_t   *motor;
    Encoder_t *enc;
    PID_t     *pid;
    const char *name;
    float min_deg, max_deg;
} CalibAxis_t;

static CalibAxis_t g_axis_az, g_axis_el;

static void Calib_SetHome(CalibAxis_t *ax)
{
    Motor_Drive(ax->motor, 0.0f);
    HAL_Delay(200);
    Encoder_Update(ax->enc);
    Encoder_SetZero(ax->enc);
    printf("[CALIB %s] HOME ayarlandi -> 0.00 deg\r\n", ax->name);
}

static void Calib_StopAll(void)
{
    Motor_Drive(&g_motor_az, 0.0f);
    Motor_Drive(&g_motor_el, 0.0f);
    printf("[CALIB] ACIL DURDUR\r\n");
}

/* --- ENCODER --- */
static void Calib_Encoder_AliveTest(CalibAxis_t *ax, uint32_t timeout_ms)
{
    printf("\r\n[ENC %s] CANLI TEST -- saftini elinizle cevirin (%lu ms)\r\n",
           ax->name, (unsigned long)timeout_ms);
    Encoder_Update(ax->enc);
    int32_t c0 = Encoder_GetCounts(ax->enc);
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < timeout_ms) {
        Encoder_Update(ax->enc);
        int32_t d = abs(Encoder_GetCounts(ax->enc) - c0);
        if (d > 20) {
            printf("[ENC %s] OK -- delta=%ld  aci=%.2f deg\r\n",
                   ax->name, (long)d, Encoder_GetAngleDeg(ax->enc));
            return;
        }
        HAL_Delay(50);
    }
    printf("[ENC %s] FAIL -- hareket algilanmadi\r\n", ax->name);
}

static void Calib_Encoder_DirectionTest(CalibAxis_t *ax)
{
    printf("\r\n[ENC %s] YON TESTI -- kisa pozitif PWM uygulanacak\r\n", ax->name);
    Encoder_Update(ax->enc);
    int32_t c0 = Encoder_GetCounts(ax->enc);
    Motor_Drive(ax->motor, 0.30f);
    HAL_Delay(500);
    Motor_Drive(ax->motor, 0.0f);
    HAL_Delay(150);
    Encoder_Update(ax->enc);
    int32_t d = Encoder_GetCounts(ax->enc) - c0;
    printf("[ENC %s] delta=%ld sayim\r\n", ax->name, (long)d);
    if (abs(d) < 50) {
        printf("[ENC %s] FAIL -- motor donmedi veya encoder okuyamiyor\r\n", ax->name);
    } else if (d < 0) {
        ax->enc->direction = -ax->enc->direction;
        printf("[ENC %s] YON TERS -- direction otomatik degistirildi\r\n", ax->name);
    } else {
        printf("[ENC %s] YON DOGRU\r\n", ax->name);
    }
}

static void Calib_Encoder_AutoMeasure(CalibAxis_t *ax, uint32_t window_ms)
{
    printf("\r\n[ENC %s] OTOMATIK CPR OLCUMU\r\n", ax->name);
    printf("  Motor saftini ELINIZLE TAM 1 TUR cevirin. (%lu ms)\r\n",
           (unsigned long)window_ms);
    Motor_Drive(ax->motor, 0.0f);
    HAL_Delay(300);
    Encoder_Update(ax->enc);
    int32_t c0 = Encoder_GetCounts(ax->enc);
    uint32_t t0 = HAL_GetTick();
    uint32_t last_log = 0;
    while ((HAL_GetTick() - t0) < window_ms) {
        Encoder_Update(ax->enc);
        uint32_t el = HAL_GetTick() - t0;
        if (el - last_log >= 500) {
            last_log = el;
            printf("  ... anlik delta = %ld\r\n",
                   (long)(Encoder_GetCounts(ax->enc) - c0));
        }
        HAL_Delay(20);
    }
    int32_t total = abs(Encoder_GetCounts(ax->enc) - c0);
    float cpr = (float)total / 4.0f;
    printf("[ENC %s] Toplam (4*CPR) = %ld  ->  CPR ~ %.1f\r\n",
           ax->name, (long)total, cpr);
    printf("[ENC %s] config.h icin: %s_ENCODER_CPR = %.1ff\r\n",
           ax->name, ax->name, cpr);
}

static void Calib_Encoder_LiveMonitor(CalibAxis_t *ax)
{
    printf("\r\n[ENC %s] CANLI MONITOR -- 'q' ile cik\r\n", ax->name);
    printf("  zaman(ms) | sayim | aci(deg)\r\n");
    uint32_t t0 = HAL_GetTick();
    while (!uart_abort_check()) {
        Encoder_Update(ax->enc);
        printf("  %8lu  | %7ld | %8.2f\r\n",
               (unsigned long)(HAL_GetTick() - t0),
               (long)Encoder_GetCounts(ax->enc),
               Encoder_GetAngleDeg(ax->enc));
        HAL_Delay(100);
    }
    printf("[ENC %s] monitor kapatildi\r\n", ax->name);
}

/* --- MOTOR --- */
static void Calib_Motor_Jog(CalibAxis_t *ax, float speed, uint32_t duration_ms)
{
    printf("\r\n[MOT %s] JOG hiz=%.2f sure=%lu ms\r\n",
           ax->name, speed, (unsigned long)duration_ms);
    Encoder_Update(ax->enc);
    float a0 = Encoder_GetAngleDeg(ax->enc);
    uint32_t t0 = HAL_GetTick();
    Motor_Drive(ax->motor, speed);
    while ((HAL_GetTick() - t0) < duration_ms) {
        Encoder_Update(ax->enc);
        float a = Encoder_GetAngleDeg(ax->enc);
        if (a < ax->min_deg || a > ax->max_deg) {
            printf("[MOT %s] LIMIT (%.2f deg)\r\n", ax->name, a);
            break;
        }
        if (uart_abort_check()) break;
        HAL_Delay(20);
    }
    Motor_Drive(ax->motor, 0.0f);
    HAL_Delay(100);
    Encoder_Update(ax->enc);
    float a1 = Encoder_GetAngleDeg(ax->enc);
    printf("[MOT %s] JOG bitti  baslangic=%.2f bitis=%.2f delta=%.2f\r\n",
           ax->name, a0, a1, a1 - a0);
}

static void Calib_Motor_FindDeadband(CalibAxis_t *ax)
{
    printf("\r\n[MOT %s] OLU BOLGE OLCUMU (0.05 -> 0.50, 0.01 adim)\r\n", ax->name);
    for (float duty = 0.05f; duty <= 0.50f; duty += 0.01f) {
        Encoder_Update(ax->enc);
        int32_t c0 = Encoder_GetCounts(ax->enc);
        Motor_Drive(ax->motor, duty);
        HAL_Delay(300);
        Motor_Drive(ax->motor, 0.0f);
        HAL_Delay(200);
        Encoder_Update(ax->enc);
        int32_t d = abs(Encoder_GetCounts(ax->enc) - c0);
        printf("  duty=%.2f delta=%ld\r\n", duty, (long)d);
        if (d > 100) {
            printf("[MOT %s] OLU BOLGE ~ duty=%.2f\r\n", ax->name, duty);
            return;
        }
        if (uart_abort_check()) return;
    }
    printf("[MOT %s] olu bolge bulunamadi\r\n", ax->name);
}

static void Calib_Motor_OpenLoopStep(CalibAxis_t *ax, float duty, uint32_t duration_ms)
{
    printf("\r\n[MOT %s] ACIK DONGU STEP duty=%.2f sure=%lu ms\r\n",
           ax->name, duty, (unsigned long)duration_ms);
    printf("  zaman(ms) | aci(deg)\r\n");
    Encoder_Update(ax->enc);
    uint32_t t0 = HAL_GetTick();
    Motor_Drive(ax->motor, duty);
    while ((HAL_GetTick() - t0) < duration_ms) {
        Encoder_Update(ax->enc);
        printf("  %8lu  | %8.2f\r\n",
               (unsigned long)(HAL_GetTick() - t0),
               Encoder_GetAngleDeg(ax->enc));
        float a = Encoder_GetAngleDeg(ax->enc);
        if (a < ax->min_deg || a > ax->max_deg) {
            printf("[MOT %s] LIMIT!\r\n", ax->name);
            break;
        }
        if (uart_abort_check()) break;
        HAL_Delay(20);
    }
    Motor_Drive(ax->motor, 0.0f);
    printf("[MOT %s] STEP bitti\r\n", ax->name);
}

static void Calib_Motor_MeasureKv(CalibAxis_t *ax, float duty, uint32_t duration_ms)
{
    printf("\r\n[MOT %s] Kv OLCUMU duty=%.2f sure=%lu ms\r\n",
           ax->name, duty, (unsigned long)duration_ms);
    Encoder_Update(ax->enc);
    float a0 = Encoder_GetAngleDeg(ax->enc);
    Motor_Drive(ax->motor, duty);
    HAL_Delay(duration_ms);
    Motor_Drive(ax->motor, 0.0f);
    HAL_Delay(50);
    Encoder_Update(ax->enc);
    float a1 = Encoder_GetAngleDeg(ax->enc);
    float dt = (float)duration_ms / 1000.0f;
    float omega = (a1 - a0) / dt;
    float kv = omega / duty;
    printf("[MOT %s] omega=%.2f deg/s  Kv=%.2f\r\n", ax->name, omega, kv);
}

/* --- PID --- */
static void Calib_PID_Step(CalibAxis_t *ax, float target_deg, uint32_t duration_ms)
{
    printf("\r\n[PID %s] KAPALI DONGU STEP  hedef=%.2f deg  sure=%lu ms\r\n",
           ax->name, target_deg, (unsigned long)duration_ms);
    printf("  zaman(ms) | aci(deg) | hata | pwm\r\n");
    PID_Reset(ax->pid);
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < duration_ms) {
        Encoder_Update(ax->enc);
        float meas = Encoder_GetAngleDeg(ax->enc);
        float u = PID_Update(ax->pid, target_deg, meas);
        Motor_Drive(ax->motor, u);
        printf("  %8lu  | %8.2f | %6.2f | %5.2f\r\n",
               (unsigned long)(HAL_GetTick() - t0),
               meas, target_deg - meas, u);
        if (uart_abort_check()) break;
        HAL_Delay(20);
    }
    Motor_Drive(ax->motor, 0.0f);
    printf("[PID %s] bitti\r\n", ax->name);
}

static void Calib_PID_ZN(float Ku, float Tu_s, float *kp, float *ki, float *kd)
{
    *kp = 0.6f   * Ku;
    *ki = 1.2f   * Ku / Tu_s;
    *kd = 0.075f * Ku * Tu_s;
    printf("[PID ZN] Ku=%.2f Tu=%.2f -> Kp=%.3f Ki=%.3f Kd=%.3f\r\n",
           Ku, Tu_s, *kp, *ki, *kd);
}

/* ============================================================================
 *                       11)  UART MENU
 * ============================================================================ */
static void uart_print_menu(void)
{
    printf("\r\n");
    printf("======================================================\r\n");
    printf("   SOLAR TRACKER - KALIBRASYON MENUSU\r\n");
    printf("======================================================\r\n");
    printf("  m  : Bu menuyu yazdir\r\n");
    printf("  s  : Sistem durumu\r\n");
    printf("  h  : HOME ayarla\r\n");
    printf("\r\n");
    printf("  -- ENCODER --\r\n");
    printf("  1 : Encoder canlilik testi\r\n");
    printf("  2 : Encoder yon testi\r\n");
    printf("  3 : Otomatik CPR olcumu\r\n");
    printf("  4 : Canli encoder monitor ('q' ile cik)\r\n");
    printf("\r\n");
    printf("  -- MOTOR --\r\n");
    printf("  5 : Motor jog\r\n");
    printf("  6 : Olu bolge tarama\r\n");
    printf("  7 : Acik dongu step\r\n");
    printf("  8 : Kv olcumu\r\n");
    printf("\r\n");
    printf("  -- PID --\r\n");
    printf("  9 : PID kapali dongu step\r\n");
    printf("  P : PID kazanc gir\r\n");
    printf("  Z : Ziegler-Nichols hesabi\r\n");
    printf("\r\n");
    printf("  -- ZAMAN / KONUM --\r\n");
    printf("  T : RTC saatini ayarla\r\n");
    printf("  L : Enlem/boylam ayarla\r\n");
    printf("\r\n");
    printf("  q : ACIL DURDUR\r\n");
    printf("  x : Menuden cik\r\n");
    printf("======================================================\r\n> ");
}

static CalibAxis_t* uart_select_axis(void)
{
    printf("Eksen sec (1=AZ, 2=EL): ");
    char buf[8];
    if (!uart_read_line(buf, sizeof(buf), 15000)) return NULL;
    return (buf[0] == '2') ? &g_axis_el : &g_axis_az;
}

static void uart_show_status(void)
{
    Encoder_Update(&g_enc_az);
    Encoder_Update(&g_enc_el);

    RTC_TimeTypeDef tm; RTC_DateTypeDef dr;
    HAL_RTC_GetTime(&hrtc, &tm, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &dr, RTC_FORMAT_BIN);

    SunDateTime_t utc;
    int hour_utc = (int)tm.Hours - SITE_TIMEZONE_HOURS;
    int day = dr.Date, mon = dr.Month, yr = 2000 + dr.Year;
    if (hour_utc < 0) { hour_utc += 24; day -= 1; }
    utc.year = yr; utc.month = mon; utc.day = day;
    utc.hour = (uint8_t)hour_utc; utc.minute = tm.Minutes; utc.second = tm.Seconds;

    SunPosition_t sun;
    SunPSA_Compute(&utc, g_latitude, g_longitude, &sun);

    printf("\r\n--- SISTEM DURUMU ---\r\n");
    printf("Yerel saat : %04d-%02d-%02d %02d:%02d:%02d (UTC+%d)\r\n",
           yr, mon, dr.Date, tm.Hours, tm.Minutes, tm.Seconds,
           SITE_TIMEZONE_HOURS);
    printf("Konum      : lat=%.4f lon=%.4f\r\n", g_latitude, g_longitude);
    printf("Gunes      : az=%.2f  el=%.2f  zen=%.2f\r\n",
           sun.azimuth_deg, sun.elevation_deg, sun.zenith_deg);
    printf("AZ ekseni  : %.2f deg (sayim=%ld)\r\n",
           Encoder_GetAngleDeg(&g_enc_az), (long)Encoder_GetCounts(&g_enc_az));
    printf("EL ekseni  : %.2f deg (sayim=%ld)\r\n",
           Encoder_GetAngleDeg(&g_enc_el), (long)Encoder_GetCounts(&g_enc_el));
    printf("---------------------\r\n");
}

static void uart_set_rtc(void)
{
    printf("\r\n--- RTC SAATI AYARLA ---\r\n");
    int y  = uart_prompt_int("Yil",  2026);
    int mo = uart_prompt_int("Ay",   5);
    int d  = uart_prompt_int("Gun",  16);
    int hh = uart_prompt_int("Saat", 12);
    int mm = uart_prompt_int("Dak",  0);
    int ss = uart_prompt_int("Sn",   0);

    RTC_DateTypeDef dr = {0};
    RTC_TimeTypeDef tm = {0};
    dr.Year = (uint8_t)(y - 2000);
    dr.Month = (uint8_t)mo; dr.Date = (uint8_t)d; dr.WeekDay = 1;
    tm.Hours = (uint8_t)hh; tm.Minutes = (uint8_t)mm; tm.Seconds = (uint8_t)ss;
    HAL_RTC_SetDate(&hrtc, &dr, RTC_FORMAT_BIN);
    HAL_RTC_SetTime(&hrtc, &tm, RTC_FORMAT_BIN);
    printf("RTC: %04d-%02d-%02d %02d:%02d:%02d\r\n", y, mo, d, hh, mm, ss);
}

static void uart_set_location(void)
{
    printf("\r\n--- KONUM AYARLA ---\r\n");
    g_latitude  = uart_prompt_float("Enlem",  g_latitude);
    g_longitude = uart_prompt_float("Boylam", g_longitude);
    printf("Konum: lat=%.4f lon=%.4f\r\n", g_latitude, g_longitude);
}

static volatile uint8_t g_menu_in_command = 0;

static void uart_handle_key(char key)
{
    CalibAxis_t *ax = NULL;
    g_menu_in_command = 1;

    switch (key) {
    case 'm': case 'M': uart_print_menu(); break;
    case 's': case 'S': uart_show_status(); break;
    case 'h': case 'H':
        ax = uart_select_axis();
        if (ax) Calib_SetHome(ax);
        break;

    case '1': ax = uart_select_axis(); if (ax) Calib_Encoder_AliveTest(ax, 10000); break;
    case '2': ax = uart_select_axis(); if (ax) Calib_Encoder_DirectionTest(ax);    break;
    case '3': ax = uart_select_axis(); if (ax) Calib_Encoder_AutoMeasure(ax, 15000); break;
    case '4': ax = uart_select_axis(); if (ax) Calib_Encoder_LiveMonitor(ax);      break;

    case '5': {
        ax = uart_select_axis(); if (!ax) break;
        float spd = uart_prompt_float("Hiz (-1..+1)", 0.30f);
        int   dur = uart_prompt_int  ("Sure (ms)",   1000);
        Calib_Motor_Jog(ax, spd, (uint32_t)dur);
        break;
    }
    case '6': ax = uart_select_axis(); if (ax) Calib_Motor_FindDeadband(ax); break;
    case '7': {
        ax = uart_select_axis(); if (!ax) break;
        float duty = uart_prompt_float("Duty (0..1)", 0.40f);
        int   dur  = uart_prompt_int  ("Sure (ms)",   1500);
        Calib_Motor_OpenLoopStep(ax, duty, (uint32_t)dur);
        break;
    }
    case '8': {
        ax = uart_select_axis(); if (!ax) break;
        float duty = uart_prompt_float("Duty (0..1)", 0.50f);
        int   dur  = uart_prompt_int  ("Sure (ms)",   1000);
        Calib_Motor_MeasureKv(ax, duty, (uint32_t)dur);
        break;
    }

    case '9': {
        ax = uart_select_axis(); if (!ax) break;
        float tgt = uart_prompt_float("Hedef aci (deg)", 30.0f);
        int   dur = uart_prompt_int  ("Sure (ms)",      3000);
        Calib_PID_Step(ax, tgt, (uint32_t)dur);
        break;
    }
    case 'p': case 'P': {
        ax = uart_select_axis(); if (!ax) break;
        float kp = uart_prompt_float("Kp", ax->pid->kp);
        float ki = uart_prompt_float("Ki", ax->pid->ki);
        float kd = uart_prompt_float("Kd", ax->pid->kd);
        PID_SetGains(ax->pid, kp, ki, kd);
        PID_Reset(ax->pid);
        printf("[PID %s] Kp=%.3f Ki=%.3f Kd=%.3f\r\n", ax->name, kp, ki, kd);
        break;
    }
    case 'z': case 'Z': {
        float Ku = uart_prompt_float("Ku", 4.0f);
        float Tu = uart_prompt_float("Tu (s)", 0.5f);
        float kp, ki, kd;
        Calib_PID_ZN(Ku, Tu, &kp, &ki, &kd);
        ax = uart_select_axis();
        if (ax) {
            PID_SetGains(ax->pid, kp, ki, kd);
            PID_Reset(ax->pid);
            printf("[PID %s] yeni kazanclar uygulandi\r\n", ax->name);
        }
        break;
    }

    case 't': case 'T': uart_set_rtc();      break;
    case 'l': case 'L': uart_set_location(); break;

    case 'q': case 'Q': Calib_StopAll(); break;
    case 'x': case 'X':
        printf("\r\nMenuden cikildi, takip moduna donuluyor...\r\n");
        break;

    case '\r': case '\n': case 0: break;
    default:
        printf("\r\nGecersiz tus: '%c' (0x%02X). 'm' ile menu.\r\n",
               key, (unsigned)key);
        break;
    }
    printf("\r\n> ");
    g_menu_in_command = 0;
}

static void uart_poll(void)
{
    if (!g_uart_rx_ready || g_menu_in_command) return;
    char c = (char)g_uart_rx_byte;
    g_uart_rx_ready = 0;
    HAL_UART_Receive_IT(&huart1, (uint8_t*)&g_uart_rx_byte, 1);
    HAL_UART_Transmit(&huart1, (uint8_t*)&c, 1, 50);
    HAL_UART_Transmit(&huart1, (uint8_t*)"\r\n", 2, 50);
    uart_handle_key(c);
}

/* HAL UART RX callback */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        g_uart_rx_ready = 1;
        if (g_uart_rx_byte == 'q' || g_uart_rx_byte == 'Q') {
            g_uart_abort_flag = 1;
        }
    }
}

/* ============================================================================
 *                       12)  TRACKER DURUM MAKINESI
 * ============================================================================ */
typedef enum {
    TRK_IDLE = 0,
    TRK_TRACKING,
    TRK_PARK
} TrackerState_t;

static TrackerState_t g_state = TRK_IDLE;
static uint32_t g_last_sun_ms = 0;
static float g_target_az = 0.0f;
static float g_target_el = 0.0f;
static SunPosition_t g_sun;

static void tracker_read_utc(SunDateTime_t *dt)
{
    RTC_TimeTypeDef tm; RTC_DateTypeDef dr;
    HAL_RTC_GetTime(&hrtc, &tm, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &dr, RTC_FORMAT_BIN);
    int hour_utc = (int)tm.Hours - SITE_TIMEZONE_HOURS;
    int day = dr.Date, mon = dr.Month, yr = 2000 + dr.Year;
    if (hour_utc < 0) { hour_utc += 24; day -= 1; }
    if (hour_utc > 23){ hour_utc -= 24; day += 1; }
    dt->year = yr; dt->month = mon; dt->day = day;
    dt->hour = (uint8_t)hour_utc; dt->minute = tm.Minutes; dt->second = tm.Seconds;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void tracker_update_sun(void)
{
    SunDateTime_t utc;
    tracker_read_utc(&utc);
    SunPSA_Compute(&utc, g_latitude, g_longitude, &g_sun);
    g_target_az = clampf(g_sun.azimuth_deg,   AZ_MIN_DEG, AZ_MAX_DEG);
    g_target_el = clampf(g_sun.elevation_deg, EL_MIN_DEG, EL_MAX_DEG);
}

static void tracker_control_axis(CalibAxis_t *ax, float target_deg)
{
    Encoder_Update(ax->enc);
    float meas = Encoder_GetAngleDeg(ax->enc);
    float u = PID_Update(ax->pid, target_deg, meas);
    Motor_Drive(ax->motor, u);
}

static void tracker_step(void)
{
    /* Kalibrasyon menusu calisirken takip durdurulur */
    if (g_menu_in_command) {
        return;
    }
    uint32_t now = HAL_GetTick();

    switch (g_state) {
    case TRK_IDLE:
        Motor_Drive(&g_motor_az, 0.0f);
        Motor_Drive(&g_motor_el, 0.0f);
        if ((now - g_last_sun_ms) > (SUN_UPDATE_PERIOD_S * 1000U)) {
            tracker_update_sun();
            g_last_sun_ms = now;
            g_state = (g_sun.elevation_deg < 0.0f) ? TRK_PARK : TRK_TRACKING;
        }
        break;

    case TRK_TRACKING:
        if ((now - g_last_sun_ms) > (SUN_UPDATE_PERIOD_S * 1000U)) {
            tracker_update_sun();
            g_last_sun_ms = now;
            if (g_sun.elevation_deg < 0.0f) { g_state = TRK_PARK; break; }
        }
        tracker_control_axis(&g_axis_az, g_target_az);
        tracker_control_axis(&g_axis_el, g_target_el);
        break;

    case TRK_PARK:
        tracker_control_axis(&g_axis_az, PARK_AZIMUTH_DEG);
        tracker_control_axis(&g_axis_el, PARK_ELEVATION_DEG);
        if ((now - g_last_sun_ms) > (SUN_UPDATE_PERIOD_S * 1000U)) {
            tracker_update_sun();
            g_last_sun_ms = now;
            if (g_sun.elevation_deg > 1.0f) g_state = TRK_TRACKING;
        }
        break;
    }
}

/* ============================================================================
 *                       13)  RTC ILK ACILIS
 * ============================================================================ */
#define RTC_MAGIC_WORD 0x32F2

static void rtc_init_if_needed(void)
{
    if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1) == RTC_MAGIC_WORD) return;
    RTC_DateTypeDef dr = {0};
    RTC_TimeTypeDef tm = {0};
    dr.Year    = (uint8_t)(INIT_YEAR - 2000);
    dr.Month   = INIT_MONTH;
    dr.Date    = INIT_DAY;
    dr.WeekDay = INIT_WEEKDAY;
    tm.Hours   = INIT_HOUR;
    tm.Minutes = INIT_MINUTE;
    tm.Seconds = INIT_SECOND;
    HAL_RTC_SetDate(&hrtc, &dr, RTC_FORMAT_BIN);
    HAL_RTC_SetTime(&hrtc, &tm, RTC_FORMAT_BIN);
    HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, RTC_MAGIC_WORD);
}

/* ============================================================================
 *                       14)  MAIN
 * ============================================================================ */
int main(void)
{
    /* CubeMX otomatik init */
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_TIM1_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_USART1_UART_Init();
    MX_RTC_Init();

    rtc_init_if_needed();

    /* --- Motor AZ --- */
    g_motor_az.htim         = AZ_PWM_TIM;
    g_motor_az.channel_r    = AZ_CHANNEL_R;
    g_motor_az.channel_l    = AZ_CHANNEL_L;
    g_motor_az.r_en_port    = AZ_R_EN_PORT; g_motor_az.r_en_pin = AZ_R_EN_PIN;
    g_motor_az.l_en_port    = AZ_L_EN_PORT; g_motor_az.l_en_pin = AZ_L_EN_PIN;
    g_motor_az.pwm_max      = PWM_MAX;
    g_motor_az.pwm_min_duty = PWM_MIN_DUTY;
    Motor_Init(&g_motor_az);

    /* --- Motor EL --- */
    g_motor_el.htim         = EL_PWM_TIM;
    g_motor_el.channel_r    = EL_CHANNEL_R;
    g_motor_el.channel_l    = EL_CHANNEL_L;
    g_motor_el.r_en_port    = EL_R_EN_PORT; g_motor_el.r_en_pin = EL_R_EN_PIN;
    g_motor_el.l_en_port    = EL_L_EN_PORT; g_motor_el.l_en_pin = EL_L_EN_PIN;
    g_motor_el.pwm_max      = PWM_MAX;
    g_motor_el.pwm_min_duty = PWM_MIN_DUTY;
    Motor_Init(&g_motor_el);

    /* --- Encoder'lar --- */
    Encoder_Init(&g_enc_az, AZ_ENC_TIM, AZ_COUNTS_PER_DEG, +1);
    Encoder_Init(&g_enc_el, EL_ENC_TIM, EL_COUNTS_PER_DEG, +1);

    /* --- PID --- */
    const float dt = 1.0f / (float)CONTROL_LOOP_HZ;
    PID_Init(&g_pid_az, AZ_PID_KP, AZ_PID_KI, AZ_PID_KD, -1.0f, 1.0f, dt);
    PID_Init(&g_pid_el, EL_PID_KP, EL_PID_KI, EL_PID_KD, -1.0f, 1.0f, dt);

    /* --- CalibAxis sarmalayicilari --- */
    g_axis_az.motor = &g_motor_az; g_axis_az.enc = &g_enc_az; g_axis_az.pid = &g_pid_az;
    g_axis_az.name  = "AZ"; g_axis_az.min_deg = AZ_MIN_DEG; g_axis_az.max_deg = AZ_MAX_DEG;
    g_axis_el.motor = &g_motor_el; g_axis_el.enc = &g_enc_el; g_axis_el.pid = &g_pid_el;
    g_axis_el.name  = "EL"; g_axis_el.min_deg = EL_MIN_DEG; g_axis_el.max_deg = EL_MAX_DEG;

    /* --- UART RX interrupt baslat --- */
    HAL_UART_Receive_IT(&huart1, (uint8_t*)&g_uart_rx_byte, 1);

    HAL_Delay(200);
    printf("\r\n\r\n#### Solar Tracker basladi ####\r\n");
    printf("UART %u baud  -  'm' tusu ile menuyu gor\r\n", UART_BAUDRATE);
    uart_print_menu();

    uint32_t last_ctrl_ms = HAL_GetTick();
    const uint32_t ctrl_period_ms = 1000U / CONTROL_LOOP_HZ;

    while (1)
    {
        uint32_t now = HAL_GetTick();
        if ((now - last_ctrl_ms) >= ctrl_period_ms) {
            last_ctrl_ms = now;
            tracker_step();
        }
        uart_poll();
    }
}

/* ============================================================================
 *                       15)  CubeMX OTOMATIK FONKSIYONLAR
 *  Asagidaki fonksiyonlari CubeMX kendi olusturur. STM32CubeIDE'de "Generate
 *  Code" basildiginda main.c'de zaten gelirler. Bu dosyada placeholder
 *  birakildi -- CubeMX cikisini buraya yapistirip duzenle.
 * ============================================================================ */
void SystemClock_Config(void) {
    /* CubeMX uretsin: HSE + PLLx9 -> 72 MHz */
}
static void MX_GPIO_Init(void) {
    /* CubeMX uretsin: PB12-PB15 = Output PP, default LOW */
}
static void MX_TIM1_Init(void) {
    /* CubeMX uretsin: TIM1 PWM CH1+CH4, ARR=999, PSC=0 */
}
static void MX_TIM2_Init(void) {
    /* CubeMX uretsin: TIM2 Encoder TI1+TI2, ARR=65535 */
}
static void MX_TIM3_Init(void) {
    /* CubeMX uretsin: TIM3 PWM CH3+CH4, ARR=999, PSC=0 */
}
static void MX_TIM4_Init(void) {
    /* CubeMX uretsin: TIM4 Encoder TI1+TI2, ARR=65535 */
}
static void MX_USART1_UART_Init(void) {
    /* CubeMX uretsin: 115200 8N1, RX interrupt */
}
static void MX_RTC_Init(void) {
    /* CubeMX uretsin: LSE, BCD format */
}

/* Hata yakalayici (CubeMX uretir) */
void Error_Handler(void) {
    __disable_irq();
    while (1) { }
}
