/*
 * HX711_TEST — автономна діагностична прошивка для HX711 на стапелі.
 *
 * Збирається ЗАМІСТЬ основної прошивки (main.c вимикається тим самим прапором):
 *   PlatformIO:  env "hx711_test"          (pio run -e hx711_test -t upload)
 *   Makefile:    make HX711_TEST=1         → build_hxtest/HX711_test.hex
 *
 * Мотор НЕ керується: STEP не генерується, ENABLE = HIGH (драйвер вимкнено).
 *
 * LCD 20x4:
 *   0: "HX711 TEST PB0/PA7"
 *   1: "RAW:+12345678  10Hz"  сирий 24-біт код і частота відліків
 *   2: "D:+1234567 PP:12345"  зміна від нуля (BTN енкодера = нуль), шум p-p за 1 с
 *   3: статус / діагноз
 *
 * Статуси рядка 3:
 *   OK                — дані йдуть, код у нормальному діапазоні
 *   SATURATED (A+/A-) — код упертий у межу: обрив/КЗ сигнальних проводів моста
 *   NO DATA DOUT FLOAT— PB0 ніхто не тримає: обрив DOUT або HX711 без живлення
 *   NO DATA DOUT HIGH — HX711 тримає DOUT=1: живий, але не конвертує
 *                       (SCK завис/обрив, немає AVDD/збудження, неправильно RATE)
 *   NO DATA DOUT LOW  — DOUT притиснутий до GND (КЗ або HX711 без живлення
 *                       тягне вхід через захисні діоди)
 *   SCK FAULT         — PA7 не піднімається в HIGH: КЗ SCK на GND
 */
#ifdef HX711_TEST

#include "main.h"
#include "i2c.h"
#include "gpio.h"
#include <stdio.h>
#include <string.h>

void SystemClock_Config(void);

/* ===== LCD2004 через PCF8574 ===== */
#define LCD_ADDR      (0x27 << 1)
#define LCD_ADDR_ALT  (0x3F << 1)
#define LCD_RS        0x01
#define LCD_EN        0x04
#define LCD_BL        0x08

static uint16_t s_lcd_addr = LCD_ADDR;
static const uint8_t ROW_ADDR[4] = { 0x00, 0x40, 0x14, 0x54 };

static void pcf_write(uint8_t b)
{
    HAL_I2C_Master_Transmit(&hi2c1, s_lcd_addr, &b, 1, 5);
}

static void lcd_nibble(uint8_t n, uint8_t f)
{
    uint8_t b = (n & 0xF0) | f | LCD_BL;
    pcf_write(b | LCD_EN);
    pcf_write(b);
}

static void lcd_byte(uint8_t d, uint8_t f)
{
    lcd_nibble(d & 0xF0, f);
    lcd_nibble((uint8_t)(d << 4), f);
}

static void lcd_line(uint8_t row, const char *s)
{
    char buf[21];
    size_t n = strlen(s);
    if (n > 20) n = 20;
    memcpy(buf, s, n);
    memset(buf + n, ' ', 20 - n);
    buf[20] = 0;
    lcd_byte(0x80 | ROW_ADDR[row & 3], 0);
    for (int i = 0; i < 20; i++) lcd_byte((uint8_t)buf[i], LCD_RS);
}

static void lcd_init(void)
{
    if (HAL_I2C_IsDeviceReady(&hi2c1, LCD_ADDR, 2, 10) != HAL_OK &&
        HAL_I2C_IsDeviceReady(&hi2c1, LCD_ADDR_ALT, 2, 10) == HAL_OK) {
        s_lcd_addr = LCD_ADDR_ALT;
    }
    HAL_Delay(50);
    lcd_nibble(0x30, 0); HAL_Delay(5);
    lcd_nibble(0x30, 0); HAL_Delay(2);
    lcd_nibble(0x30, 0); HAL_Delay(2);
    lcd_nibble(0x20, 0); HAL_Delay(2);
    lcd_byte(0x28, 0); HAL_Delay(1);
    lcd_byte(0x0C, 0); HAL_Delay(1);
    lcd_byte(0x01, 0); HAL_Delay(2);
    lcd_byte(0x06, 0); HAL_Delay(1);
}

/* ===== Точні затримки через DWT ===== */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((DWT->CYCCNT - start) < ticks) { }
}

/* ===== Низький рівень HX711 ===== */
static inline void sck(int hi)
{
    HX_CLK_GPIO_Port->BSRR = hi ? HX_CLK_Pin : ((uint32_t)HX_CLK_Pin << 16U);
}

static inline int dout(void)
{
    return (HX_DAT_GPIO_Port->IDR & HX_DAT_Pin) ? 1 : 0;
}

static void dout_pull(uint32_t pull)
{
    GPIO_InitTypeDef g = {0};
    g.Pin  = HX_DAT_Pin;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = pull;
    HAL_GPIO_Init(HX_DAT_GPIO_Port, &g);
}

/* Повільний, «з запасом» біт-бенг: 1 мкс HIGH / 1 мкс LOW. */
static int32_t hx_read(void)
{
    int32_t v = 0;
    __disable_irq();
    for (int i = 0; i < 24; i++) {
        sck(1); delay_us(1);
        v = (v << 1) | dout();
        sck(0); delay_us(1);
    }
    sck(1); delay_us(1); sck(0); delay_us(1);   /* 25-й такт: канал A, gain 128 */
    __enable_irq();
    if (v & 0x800000) v |= (int32_t)0xFF000000;
    return v;
}

/* Апаратний ресет HX711 (SCK HIGH > 60 мкс → power-down, LOW → старт)
 * і заодно перевірка, що лінія SCK реально піднімається. */
static int hx_reset_and_check_sck(void)
{
    sck(1);
    delay_us(5);
    int sck_hi_ok = (HX_CLK_GPIO_Port->IDR & HX_CLK_Pin) ? 1 : 0;
    delay_us(200);
    sck(0);
    delay_us(5);
    int sck_lo_ok = (HX_CLK_GPIO_Port->IDR & HX_CLK_Pin) ? 0 : 1;
    return sck_hi_ok && sck_lo_ok;
}

typedef enum { DOUT_FLOAT, DOUT_HIGH, DOUT_LOW } DoutDiag;

/* Визначити, хто тримає DOUT: міняємо внутрішню підтяжку й дивимось, чи рівень іде за нею. */
static DoutDiag dout_probe(void)
{
    dout_pull(GPIO_PULLDOWN);
    delay_us(50);
    int with_down = dout();
    dout_pull(GPIO_PULLUP);
    delay_us(50);
    int with_up = dout();

    if (with_up && !with_down) return DOUT_FLOAT;
    if (with_up && with_down)  return DOUT_HIGH;
    return DOUT_LOW;
}

/* ===== main ===== */
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    SystemCoreClockUpdate();
    dwt_init();

    MX_GPIO_Init();
    /* Безпека: драйвер мотора вимкнено, STEP у LOW */
    HAL_GPIO_WritePin(ENABLE_GPIO_Port, ENABLE_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(STEP_GPIO_Port, STEP_Pin, GPIO_PIN_RESET);

    /* I2C bus recovery як в основній прошивці */
    {
        GPIO_InitTypeDef g = {0};
        g.Pin = GPIO_PIN_6; g.Mode = GPIO_MODE_OUTPUT_OD; g.Pull = GPIO_NOPULL;
        g.Speed = GPIO_SPEED_FREQ_LOW;
        __HAL_RCC_GPIOB_CLK_ENABLE();
        HAL_GPIO_Init(GPIOB, &g);
        for (int i = 0; i < 10; i++) {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); HAL_Delay(1);
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   HAL_Delay(1);
        }
    }
    MX_I2C1_Init();
    lcd_init();
    lcd_line(0, "HX711 TEST PB0/PA7");
    lcd_line(1, "reset HX711...");

    int sck_ok = hx_reset_and_check_sck();

    int32_t  raw = 0, zero = 0, win_min = 0, win_max = 0;
    int      have_data = 0, zero_set = 0, win_valid = 0;
    uint32_t n_total = 0, n_win = 0, rate_hz = 0, pp = 0;
    uint32_t t_last_data = HAL_GetTick();
    uint32_t t_win = HAL_GetTick();
    uint32_t t_lcd = 0, t_reset = HAL_GetTick();
    int      btn_prev = 0;
    DoutDiag diag = DOUT_HIGH;

    while (1) {
        uint32_t now = HAL_GetTick();

        if (!dout()) {
            raw = hx_read();
            n_total++;
            n_win++;
            have_data = 1;
            t_last_data = now;
            if (!zero_set) { zero = raw; zero_set = 1; }
            if (!win_valid) { win_min = win_max = raw; win_valid = 1; }
            if (raw < win_min) win_min = raw;
            if (raw > win_max) win_max = raw;
        }

        /* Вікно 1 с: частота відліків і шум p-p */
        if ((now - t_win) >= 1000U) {
            rate_hz = n_win;
            pp = win_valid ? (uint32_t)(win_max - win_min) : 0;
            n_win = 0;
            win_valid = 0;
            t_win = now;
        }

        /* Кнопка енкодера (PB2, active-low) → обнулити D */
        int btn = (HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin) == GPIO_PIN_RESET);
        if (btn && !btn_prev && have_data) zero = raw;
        btn_prev = btn;

        int no_data = (now - t_last_data) > 500U;

        /* Без даних: раз на 2 с повторний ресет HX711 і діагностика DOUT */
        if (no_data && (now - t_reset) >= 2000U) {
            t_reset = now;
            sck_ok = hx_reset_and_check_sck();
            diag = dout_probe();
        }

        if ((now - t_lcd) >= 200U) {
            t_lcd = now;
            char l[24];

            if (have_data) snprintf(l, sizeof l, "RAW:%+9ld %3luHz", (long)raw, (unsigned long)rate_hz);
            else           snprintf(l, sizeof l, "RAW: ---     %3luHz", (unsigned long)rate_hz);
            lcd_line(1, l);

            if (have_data) snprintf(l, sizeof l, "D:%+8ld PP:%6lu", (long)(raw - zero), (unsigned long)pp);
            else           snprintf(l, sizeof l, "N:%lu", (unsigned long)n_total);
            lcd_line(2, l);

            const char *st;
            if (!sck_ok)                                   st = "SCK FAULT (PA7)";
            else if (no_data && diag == DOUT_FLOAT)        st = "NO DATA DOUT FLOAT";
            else if (no_data && diag == DOUT_HIGH)         st = "NO DATA DOUT HIGH";
            else if (no_data)                              st = "NO DATA DOUT LOW";
            else if (raw >= 0x7FFFF0 || raw <= -0x7FFFF0)  st = "SATURATED (A+/A-)";
            else                                           st = "OK  BTN=zero";
            lcd_line(3, st);
        }
    }
}

/* HAL timebase (TIM5) */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM5) {
        HAL_IncTick();
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 25;
    osc.PLL.PLLN = 200;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 4;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) { }
}

#endif /* HX711_TEST */
