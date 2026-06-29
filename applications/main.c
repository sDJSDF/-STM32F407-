/*
 * Fan Control — Voice(SPI) + Button + LCD + PWM (ENA switching)
 *
 * LD3320: SCK→PG7 MISO→PB15 MOSI→PB14 CS→PA8 RST→PA0 IRQ→PG6
 * Speed:  0=OFF  1=55%  2=70%  3=100%
 * Voice:  "kai ji"=开机  "guan ji"=关机  "ting zhi"=停止
 *         "sheng dang"=升档  "jiang yi dang"/"di su"=降档
 *         "di yi dang"=一档  "di er dang"=二档  "di san dang"=三档
 *         "yi dang"=一档  "er dang"=二档  "san dang"=三档
 *         "jin ru xx mo shi"=进入各模式
 *         "tui chu xx mo shi"=退出各模式
 *         "da kai yi dang"=一档  "da kai er dang"=二档  "da kai san dang"=三档
 *         "jin ru zhi neng mo shi"=智能  "jin ru wen kong mo shi"=温控
 *         "jin ru shou dong mo shi"=手动  "jin ru yu yin mo shi"=语音
 *         "tui chu xx"=退出各模式
 * Button: LEFT(PC0)=调速(Smart/Manual)  DOWN(PC1)=模式  RIGHT(PC4)=定时
 *
 * Mode:  0=GLOBAL(默认) 语音切模式+DOWN, 无调速
 *        1=SMART  温控+语音+手动
 *        2=VOICE  纯语音调速, 无切模式
 *        3=TEMP   纯温控, 出口令"退出温控"
 *        4=MANUAL 纯手动, 出口令"退出手动"
 * Switch: DOWN键 Smart→Voice→Temp→Manual (不含Global)
 *         Global下说出模式名切换, 子模式下"退出XX"回Global
 *
 * PB10: always HIGH (fan max signal)
 * PD12: TIM4_CH1 100Hz PWM → L298N ENA (actual speed control)
 *
 * Temp:  PA5 potentiometer (ADC1 CH5), incremental ±1°C steps, 15–55°C
 */
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include "ld3320.h"
#include "drv_lcd.h"

#define PIN_LED_R     GET_PIN(F, 12)
#define PIN_LED_G     GET_PIN(F, 10)   /* onboard green LED → off */
#define PIN_LED_B     GET_PIN(F, 11)   /* onboard blue LED → off */
#define PIN_IN1       GET_PIN(D, 11)   /* L298N IN1 */
#define PIN_IN2       GET_PIN(B, 11)   /* L298N IN2 */
#define PIN_ENA       GET_PIN(D, 12)   /* L298N ENA */
#define PIN_KEY0      GET_PIN(C, 0)
#define PIN_KEY_UP    GET_PIN(C, 5)   /* UP button = voice ON/OFF toggle */
#define PIN_KEY_DOWN  GET_PIN(C, 1)   /* DOWN button = cycle mode */
#define PIN_KEY_RIGHT GET_PIN(C, 4)   /* RIGHT button = timer */

/* Speed levels for TIM4_CH1 on PD12 (ENA), 100Hz PWM */
#define SPEED_OFF     0
#define SPEED_LOW     550     /* 55% */
#define SPEED_MED     700     /* 70% */
#define SPEED_HIGH    999     /* ~100%, within ARR to avoid PWM glitch */

static const int    duty[]      = {SPEED_OFF, SPEED_LOW, SPEED_MED, SPEED_HIGH};
static const char  *mode_str[]  = {"OFF ", "LOW ", "MED  ", "HIGH"};
static const int    speed_pct[] = {0, 55, 70, 100};

/* ===== 5-mode control ===== */
#define MODE_GLOBAL 0   /* global: voice mode-switch only, no speed cmds */
#define MODE_SMART  1   /* temp+voice+manual, voice overrides temp */
#define MODE_VOICE  2   /* voice speed cmds only */
#define MODE_TEMP   3   /* temp auto, exit only via "退出温控" */
#define MODE_MANUAL 4   /* LEFT key only, exit only via "退出手动" */
static const char *mode_name[] = {"Global","Smart","Voice","Temp","Manual"};
static int g_mode = MODE_GLOBAL;

/* ===== Gear memory — one slot per mode, -1 = uninitialized ===== */
static int gear_memory[5] = {-1, -1, -1, -1, -1};

/* ===== Timer (RIGHT button) ===== */
static int  timer_on;                /* 1 = countdown active */
static int  timer_left;              /* remaining seconds */
static rt_tick_t timer_tick;         /* last countdown tick */
static const int timer_presets[] = {0, 10, 30, 60, 120, 300, 600};
#define TIMER_NUM  7

/* ===== Temperature (PA5 potentiometer) & Humidity =====
 * Temp:  W203 pot → PA5 (ADC1 CH5), incremental steps ±1°C.
 *        Serial '+'/'-' sim overrides pot when active; 'r' restores.
 * Hum:   simulated from temperature (warmer → drier indoor air)
 * Auto:  Temp→Speed mapping drives fan.
 * Overheat: >50°C → force HIGH + lock  */
static int g_sensor_temp = 25;   /* °C, start at 25 */
static int g_sensor_hum  = 0;    /* %RH */
static int g_sim_temp = 0;       /* 1=serial sim, skip pot ADC */

/* ===== Kill ALL board LEDs (19等距多彩灯 + 板载LED + NeoPixel) ===== */
static void kill_all_leds(void)
{
    /* 1. Onboard RGB LED: common anode → HIGH = off */
    rt_pin_write(PIN_LED_G, PIN_HIGH);
    rt_pin_write(PIN_LED_B, PIN_HIGH);
    rt_pin_write(PIN_LED_R, PIN_HIGH);

    /* 2. Reset TIM3 peripheral clock (kill any NeoPixel PWM/DMA) */
    RCC->APB1RSTR |=  RCC_APB1RSTR_TIM3RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_TIM3RST;

    /* 3. NeoPixel data line (PA7 = TIM3_CH2 / ETH_CRS_DV)
     *    Force GPIO output LOW → WS2812B data=0 → all off */
    GPIOA->MODER &= ~(3 << 14);          /* PA7: clear mode */
    GPIOA->MODER |=  (1 << 14);          /* PA7: General purpose output */
    GPIOA->BSRR  =   (1 << 23);          /* PA7: RESET → LOW */

    /* 4. 20-LED matrix EN pin (PF2 = FSMC_A2)
     *    Force GPIO output LOW to disable LED matrix. */
    GPIOF->MODER &= ~(3 << 4);           /* PF2: clear mode */
    GPIOF->MODER |=  (1 << 4);           /* PF2: General purpose output */
    GPIOF->BSRR  =   (1 << 18);          /* PF2: RESET → LOW */

    /* 5. Kill all NeoPixel candidate data lines (PB4/PB5/PC6/PC7) */
    GPIOB->MODER &= ~((3 << 10) | (3 << 8));   /* PB5, PB4 */
    GPIOB->MODER |=   (1 << 10) | (1 << 8);
    GPIOB->BSRR  =    (1 << 21) | (1 << 20);   /* PB5, PB4: LOW */
    GPIOC->MODER &= ~((3 << 14) | (3 << 12));  /* PC7, PC6 */
    GPIOC->MODER |=   (1 << 14) | (1 << 12);
    GPIOC->BSRR  =    (1 << 23) | (1 << 22);   /* PC7, PC6: LOW */
}

/* ===== ADC1: PA5 potentiometer → CH5, 12-bit ===== */
static void adc_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

    GPIOA->MODER |= (3 << 10);              /* PA5: analog mode */

    ADC1->SMPR2 |= (7 << 15);               /* CH5: 480 cycles */
    ADC1->SQR1   = 0;                       /* 1 conversion */
    ADC1->SQR3   = 5;                       /* CH5 */
    ADC1->CR2   |= ADC_CR2_ADON;
    for (volatile int i = 0; i < 10000; i++) __asm("nop");
}

/* Read pot on PA5 → incremental temp steps.
 * Only changes when the pot is actually turned; deadband rejects all noise. */
static int read_temperature(void)
{
    static int baseline = -1, init_done = 0;
    static int virt_temp = 25;   /* start at 25°C */
    static int prev_raw = 0, stable_cnt = 0;

    ADC1->CR2 |= ADC_CR2_SWSTART;
    while (!(ADC1->SR & ADC_SR_EOC));
    uint16_t raw = ADC1->DR;

    if (!init_done) {
        baseline = prev_raw = raw;
        init_done = 1;
        return virt_temp;
    }

    /* Pot rotation changes temp. Deadband 60 filters noise, responds to turning. */
    int delta = (int)raw - prev_raw;
    if (delta > 60 || delta < -60) {
        prev_raw = raw;
        stable_cnt = 0;
    } else {
        prev_raw = raw;
        if (stable_cnt < 3) stable_cnt++;
        if (stable_cnt < 3) return virt_temp;
    }

    delta = (int)raw - baseline;
    if (delta > 60) {
        virt_temp++;
        baseline = raw;
    } else if (delta < -60) {
        virt_temp--;
        baseline = raw;
    }

    if (virt_temp < 15) virt_temp = 15;
    if (virt_temp > 55) virt_temp = 55;
    return virt_temp;
}

static int read_humidity(void)
{
    int hum = 60 - (g_sensor_temp - 25) * 2;
    if (hum < 20) hum = 20; if (hum > 95) hum = 95;
    return hum;
}

/* Temp → speed level (auto mode) with 2°C hysteresis.
 * Prevents rapid toggle at thresholds which can crash the LCD.
 * @param t     current temperature (°C)
 * @param cur   current actual speed level (for correct hysteresis) */
/* Temp→speed: <20=OFF  20~25=LOW  25~30=MED  >30=HIGH, 1°C hysteresis
 * Thresholds aligned with temp_color() for consistent display */
static int temp_to_speed(int t, int cur)
{
    int lvl;

    switch (cur) {
    case 0:  /* OFF */
        lvl = (t >= 20) ? 1 : 0;                         /* OFF→LOW @20°C */
        break;
    case 1:  /* LOW */
        if      (t <= 19) lvl = 0;                       /* LOW→OFF @19°C */
        else if (t >= 25) lvl = 2;                       /* LOW→MED @25°C */
        else              lvl = 1;
        break;
    case 2:  /* MED */
        if      (t <= 24) lvl = 1;                       /* MED→LOW @24°C */
        else if (t >= 30) lvl = 3;                       /* MED→HIGH @30°C */
        else              lvl = 2;
        break;
    case 3:  /* HIGH */
        if (t <= 29) lvl = 2;                            /* HIGH→MED @29°C */
        else         lvl = 3;
        break;
    default:  /* first run */
        if      (t < 20)  lvl = 0;
        else if (t < 25)  lvl = 1;
        else if (t < 30)  lvl = 2;
        else              lvl = 3;
        break;
    }

    return lvl;
}

static void sensors_update(void)
{
    if (!g_sim_temp)
        g_sensor_temp = read_temperature();
    g_sensor_hum = read_humidity();
}

/* ===== PWM: PB10=HIGH, PD12=TIM4_CH1 100Hz ===== */
static void pwm_init(void)
{
    /* PB10: push-pull output HIGH → tell fan to run at max */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    GPIOB->MODER   &= ~(3 << 20);
    GPIOB->MODER   |=  (1 << 20);
    GPIOB->BSRR    =   (1 << 10);             /* PB10: HIGH */

    /* PD12: TIM4_CH1, 100Hz PWM for ENA switching */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;

    GPIOD->MODER   &= ~(3 << 24);             /* PD12: AF mode */
    GPIOD->MODER   |=  (2 << 24);
    GPIOD->AFR[1]  &= ~(0xF << 16);
    GPIOD->AFR[1]  |=  (2 << 16);             /* PD12: AF2 = TIM4 */

    TIM4->PSC  = 840-1;       /* 84MHz / 840 = 100kHz */
    TIM4->ARR  = 999;         /* 100kHz / 1000 = 100Hz */
    TIM4->CCR1 = 0;           /* duty 0% initially */

    TIM4->CCMR1 &= ~(7 << 4);
    TIM4->CCMR1 |=  (6 << 4) | (1 << 3);      /* PWM mode 1 + preload */
    TIM4->CCER  |=  (1 << 0);                  /* CC1E enable */

    TIM4->CR1   |=  TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void pwm_set(unsigned int d)
{
    TIM4->CCR1 = d;
}

/* ===== LCD Layout Constants ===== */
#define TITLE_Y         0
#define SEP_Y          30

#define CARD1_Y        36
#define CARD1_INNER_Y  56
#define CARD1_BTM      94

#define CARD2_Y       100
#define CARD2_INNER_Y 118
#define CARD2_BTM     142

#define CARD3_Y       148
#define CARD3_INNER_Y 168
#define CARD3_BTM     228

#define CARD_MARGIN     4
#define CARD_R         235

/* ===== Speed → color ===== */
static uint16_t speed_color(int level)
{
    switch (level) {
    case 0:  return GRAY;
    case 1:  return CYAN;
    case 2:  return 0xFFE0;   /* bright yellow */
    case 3:  return MAGENTA;
    default: return WHITE;
    }
}

/* ===== Progress bar (horizontal) ===== */
static void lcd_draw_progress_bar(uint16_t x, uint16_t y,
                                   uint16_t w, uint16_t h,
                                   int pct, uint16_t color)
{
    /* background track */
    lcd_set_color(BLACK, BLACK);
    lcd_fill(x, y, x + w, y + h, 0x18E3);   /* dark grey track */

    if (pct > 0) {
        uint16_t fill_w = (uint16_t)((uint32_t)w * pct / 100);
        if (fill_w > w) fill_w = w;
        lcd_fill(x, y, x + fill_w, y + h, color);
    }

    /* border */
    lcd_set_color(BLACK, GRAY);
    lcd_draw_rectangle(x, y, x + w, y + h);
}

/* ===== Static layout — drawn once at boot ===== */
static void lcd_draw_static(void)
{
    lcd_set_color(BLACK, WHITE);
    lcd_clear(BLACK);

    /* Title */
    lcd_set_color(BLACK, CYAN);
    lcd_show_string(48, 4, 24, "Smart Fan");

    /* Separator line */
    lcd_set_color(BLACK, GRAY);
    lcd_draw_line(0, SEP_Y, 239, SEP_Y);

    /* ── STATUS card ── */
    lcd_set_color(BLACK, GRAY);
    lcd_draw_rectangle(CARD_MARGIN, CARD1_Y, CARD_R, CARD1_BTM);
    lcd_set_color(BLACK, GRAY175);
    lcd_show_string(12, CARD1_Y + 2, 16, "STATUS");

    /* ── ENVIRONMENT card ── */
    lcd_set_color(BLACK, GRAY);
    lcd_draw_rectangle(CARD_MARGIN, CARD2_Y, CARD_R, CARD2_BTM);
    lcd_set_color(BLACK, GRAY175);
    lcd_show_string(12, CARD2_Y + 2, 16, "ENV");

    /* ── CONTROL card ── */
    lcd_set_color(BLACK, GRAY);
    lcd_draw_rectangle(CARD_MARGIN, CARD3_Y, CARD_R, CARD3_BTM);
    lcd_set_color(BLACK, GRAY175);
    lcd_show_string(12, CARD3_Y + 2, 16, "CONTROL");

    /* static labels in control card */
    lcd_set_color(BLACK, GRAY175);
    lcd_show_string(12, CARD3_INNER_Y,      16, "Mode:");
    lcd_show_string(12, CARD3_INNER_Y + 22, 16, "Timer:");
}

/* ===== Update STATUS card (level changed) ===== */
static void lcd_update_status(int level)
{
    /* Clear content area */
    lcd_set_color(BLACK, BLACK);
    lcd_fill(CARD_MARGIN + 4, CARD1_INNER_Y, CARD_R - 4, CARD1_BTM - 4, BLACK);

    uint16_t color = speed_color(level);

    /* "Status: OFF" */
    lcd_set_color(BLACK, GRAY175);
    lcd_show_string(12, CARD1_INNER_Y, 24, "Status:");
    lcd_set_color(BLACK, color);
    lcd_show_string(120, CARD1_INNER_Y, 24, "%s", mode_str[level]);

    /* Progress bar */
    lcd_draw_progress_bar(12, CARD1_INNER_Y + 26, 180, 10,
                          speed_pct[level], color);

    /* "Speed: XX%" */
    lcd_set_color(BLACK, GRAY175);
    lcd_show_string(196, CARD1_INNER_Y + 22, 16, "%d%%", speed_pct[level]);
}

/* Temp → color (independent of current fan level, side-effect free) */
static uint16_t temp_color(int t)
{
    if      (t < 20) return GRAY;       /* OFF */
    else if (t < 25) return CYAN;       /* LOW */
    else if (t < 30) return 0xFFE0;     /* MED (yellow) */
    else             return MAGENTA;    /* HIGH */
}

/* ===== Update ENVIRONMENT card (temp / humidity changed) ===== */
static void lcd_update_env(int temp, int hum)
{
    /* No fill needed — fixed-width strings + BACK_COLOR cover old pixels */
    lcd_set_color(BLACK, GRAY175);
    lcd_show_string(12, CARD2_INNER_Y + 2, 24, "Env:");

    /* Temp color: what gear this temperature would map to */
    lcd_set_color(BLACK, temp_color(temp));
    lcd_show_string(72, CARD2_INNER_Y + 2, 24, "%2dC", temp);

    lcd_set_color(BLACK, WHITE);
    lcd_show_string(140, CARD2_INNER_Y + 2, 24, "Hum:%2d%%", hum);
}

/* ===== Update CONTROL card (mode / voice changed) ===== */
static void lcd_update_control(int ld_ok)
{
    lcd_set_color(BLACK, BLACK);
    lcd_fill(CARD_MARGIN + 4, CARD3_INNER_Y, CARD_R - 4, CARD3_BTM - 4, BLACK);

    /* Mode line */
    lcd_set_color(BLACK, GRAY175);
    lcd_show_string(12, CARD3_INNER_Y,      16, "Mode:");
    lcd_set_color(BLACK, WHITE);
    lcd_show_string(72, CARD3_INNER_Y,      16, "%s", mode_name[g_mode]);

    /* Timer label — value drawn by lcd_update_timer_digits */
    lcd_set_color(BLACK, GRAY175);
    lcd_show_string(12, CARD3_INNER_Y + 22, 16, "Timer:");
}

/* ===== Update TIMER digits only (countdown, minimal flicker) ===== */
static void lcd_update_timer_digits(int on, int seconds)
{
    /* Erase just the timer value area */
    lcd_set_color(BLACK, BLACK);
    lcd_fill(72, CARD3_INNER_Y + 22, 200, CARD3_INNER_Y + 36, BLACK);

    if (on && seconds >= 0) {
        lcd_set_color(BLACK, WHITE);
        lcd_show_string(72, CARD3_INNER_Y + 22, 16, "%02d:%02d",
                        seconds / 60, seconds % 60);
    } else {
        lcd_set_color(BLACK, GRAY);
        lcd_show_string(72, CARD3_INNER_Y + 22, 16, "OFF");
    }
}

/* ===== Full refresh (major state transitions) ===== */
static void lcd_refresh_all(int level, int ld_ok)
{
    lcd_update_status(level);
    lcd_update_env(g_sensor_temp, g_sensor_hum);
    lcd_update_control(ld_ok);
    lcd_update_timer_digits(timer_on, timer_left);
}

/* ===== Early safety init: PB10=HIGH, PD12=LOW (ENA off) at boot ===== */
static int _fan_safety_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIODEN;
    GPIOB->MODER &= ~(3 << 20);
    GPIOB->MODER |=  (1 << 20);              /* PB10: output */
    GPIOB->BSRR  =   (1 << 10);              /* PB10: HIGH → fan max signal */
    GPIOD->MODER &= ~(3 << 24);
    GPIOD->MODER |=  (1 << 24);              /* PD12: output */
    GPIOD->BSRR  =   (1 << 28);              /* PD12: LOW → ENA off */
    return 0;
}
INIT_BOARD_EXPORT(_fan_safety_init);

/* ===== Main ===== */
int main(void)
{
    int level = 0, ld_ok;
    int temp_level = -1;           /* temperature's own hysteresis state */
    int dn_debounce = 0, dn_done = 0;
    unsigned int tick       = 0;
    unsigned int voice_grace = 0;  /* smart mode: voice override countdown */
    unsigned int voice_cooldown = 0; /* non-blocking cooldown after voice cmd */
    unsigned int temp_cooldown = 0;  /* prevent temp from jumping at boundaries */

    /* GPIO */
    rt_pin_mode(PIN_LED_R, PIN_MODE_OUTPUT);
    rt_pin_mode(PIN_LED_G, PIN_MODE_OUTPUT);
    rt_pin_mode(PIN_LED_B, PIN_MODE_OUTPUT);
    rt_pin_mode(PIN_IN1, PIN_MODE_INPUT);
    rt_pin_mode(PIN_IN2, PIN_MODE_INPUT);
    rt_pin_mode(PIN_KEY0, PIN_MODE_INPUT_PULLUP);
    rt_pin_mode(PIN_KEY_UP, PIN_MODE_INPUT_PULLUP);
    rt_pin_mode(PIN_KEY_DOWN, PIN_MODE_INPUT_PULLUP);
    rt_pin_mode(PIN_KEY_RIGHT, PIN_MODE_INPUT_PULLUP);

    kill_all_leds();
    pwm_init();

    adc_init();
    sensors_update();

    ld_ok = (ld3320_init() == 0);

    drv_lcd_init(RT_NULL);

    /* Reclaim PF10/11/12 from FSMC back to GPIO for LEDs */
    GPIOF->MODER &= ~((3<<20)|(3<<22)|(3<<24));
    GPIOF->MODER |=  (1<<20)|(1<<22)|(1<<24);
    kill_all_leds();

    /* Reclaim PD12 as TIM4_CH1 — FSMC reconfigured it as A17
     * and may have gated TIM4's clock. Full PWM re-init needed. */
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;        /* re-enable TIM4 clock */
    GPIOD->MODER   &= ~(3 << 24);
    GPIOD->MODER   |=  (2 << 24);              /* PD12: AF mode */
    GPIOD->AFR[1]  &= ~(0xF << 16);
    GPIOD->AFR[1]  |=  (2 << 16);             /* PD12: AF2 = TIM4 */

    TIM4->PSC   = 840-1;       /* 84MHz / 840 = 100kHz */
    TIM4->ARR   = 999;         /* 100kHz / 1000 = 100Hz */
    TIM4->CCR1  = 0;
    TIM4->CCMR1 &= ~(7 << 4);
    TIM4->CCMR1 |=  (6 << 4) | (1 << 3);       /* PWM mode 1 + preload */
    TIM4->CCER  |=  (1 << 0);                   /* CC1E */
    TIM4->CR1   |=  TIM_CR1_ARPE | TIM_CR1_CEN;

    /* Quick fan self-test: 0.5s spin to verify PWM path */
    pwm_set(SPEED_LOW);
    rt_kprintf("[FAN] self-test PWM=%d\n", TIM4->CCR1);
    rt_thread_mdelay(500);
    pwm_set(0);

    /* Serial console for temp simulation (+/− keys) */
    rt_device_t console = rt_device_find("uart1");
    if (console) rt_device_open(console, RT_DEVICE_OFLAG_RDONLY);
    rt_kprintf("\n[TEMP-SIM] Press '+'/'-' in terminal to adj env temp, 'r' restore\n");

    pwm_set(0);
    lcd_draw_static();
    lcd_refresh_all(level, ld_ok);

    while (1) {
        /* ---- Serial temp simulation ---- */
        if (console) {
            char ch;
            if (rt_device_read(console, 0, &ch, 1) == 1) {
                if (ch == '+' || ch == '=') {
                    g_sim_temp = 1;
                    g_sensor_temp += 2;
                    if (g_sensor_temp > 55) g_sensor_temp = 55;
                    g_sensor_hum = read_humidity();
                    rt_kprintf("[SIM] Env=%dC Hum=%d%%\n", g_sensor_temp, g_sensor_hum);
                    lcd_update_env(g_sensor_temp, g_sensor_hum);
                } else if (ch == '-' || ch == '_') {
                    g_sim_temp = 1;
                    g_sensor_temp -= 2;
                    if (g_sensor_temp < 15) g_sensor_temp = 15;
                    g_sensor_hum = read_humidity();
                    rt_kprintf("[SIM] Env=%dC Hum=%d%%\n", g_sensor_temp, g_sensor_hum);
                    lcd_update_env(g_sensor_temp, g_sensor_hum);
                } else if (ch == 'r' || ch == 'R') {
                    g_sim_temp = 0;
                    sensors_update();
                    rt_kprintf("[SIM] Real pot restored: Env=%dC\n", g_sensor_temp);
                    lcd_update_env(g_sensor_temp, g_sensor_hum);
                }
            }
        }

        /* ---- Sensor update every ~20ms (fast pot response) ---- */
        if (tick % 10 == 0) {
            sensors_update();

            /* Temp-auto: temperature changes fan speed at thresholds.
             * temp_cooldown prevents rapid jumping at boundaries. */
            if (g_mode == MODE_TEMP ||
                (g_mode == MODE_SMART && voice_grace == 0)) {
                int target = temp_to_speed(g_sensor_temp, temp_level);
                if (target != temp_level && temp_cooldown == 0) {
                    temp_level = target;
                    level = target;
                    pwm_set(duty[level]);
                    rt_pin_write(PIN_LED_R, (level == 0) ? PIN_HIGH : PIN_LOW);
                    lcd_update_status(level);
                    temp_cooldown = 1500;  /* 3s lock to prevent jumping */
                    rt_kprintf("[AUTO] Env=%dC → level %d\n", g_sensor_temp, level);
                }
            }

            /* Throttled env LCD update: every ~500ms (250 ticks × 2ms) */
            if (tick % 250 == 0) {
                lcd_update_env(g_sensor_temp, g_sensor_hum);
            }
        }
        tick++;
        if (voice_grace > 0) voice_grace--;
        if (voice_cooldown > 0) voice_cooldown--;
        if (temp_cooldown > 0) temp_cooldown--;

        /* ---- DOWN: cycle mode Smart→Voice→Temp→Manual (no Global) ---- */
        {
            int kd = rt_pin_read(PIN_KEY_DOWN);

            if (kd == PIN_LOW) {
                if (dn_debounce < 3) dn_debounce++;  /* need 3 ticks (~6ms) low */
            } else {
                dn_debounce = 0;
                dn_done = 0;  /* released → ready for next press */
            }

            if (dn_debounce == 3 && !dn_done) {
                dn_done = 1;
                int old_mode = g_mode;
                gear_memory[old_mode] = level;  /* save gear for old mode */

                /* DOWN cycles Smart→Voice→Temp→Manual (Global is voice-only) */
                switch (g_mode) {
                case MODE_GLOBAL: g_mode = MODE_SMART;  break;
                case MODE_SMART:  g_mode = MODE_VOICE;  break;
                case MODE_VOICE:  g_mode = MODE_TEMP;   break;
                case MODE_TEMP:   g_mode = MODE_MANUAL; break;
                case MODE_MANUAL: g_mode = MODE_SMART;  break;
                default:          g_mode = MODE_SMART;  break;
                }

                /* Restore gear: only Temp always follows sensor;
                 * Smart/Voice/Manual use memory. */
                if (g_mode == MODE_TEMP) {
                    voice_grace = 0;
                    temp_level = temp_to_speed(g_sensor_temp, -1);
                    level = temp_level;
                } else if (gear_memory[g_mode] >= 0) {
                    level = gear_memory[g_mode];
                } else if (g_mode == MODE_SMART) {
                    voice_grace = 0;
                    temp_level = temp_to_speed(g_sensor_temp, -1);
                    level = temp_level;
                } else {
                    level = 0;  /* Voice / Manual first entry: OFF */
                }
                pwm_set(duty[level]);
                rt_pin_write(PIN_LED_R, (level == 0) ? PIN_HIGH : PIN_LOW);

                if ((g_mode == MODE_VOICE || g_mode == MODE_SMART) && ld_ok)
                    ld3320_restart();
                lcd_refresh_all(level, ld_ok);
                rt_kprintf("[MODE] → %s lvl=%d\n", mode_name[g_mode], level);
            }
        }

        /* ---- Voice (mode-dependent dispatch) ---- */
        if (ld_ok && voice_cooldown == 0) {
            int v = ld3320_poll();
            if (v != VOICE_CMD_NONE) {
                int lvl_changed = 0;
                int mode_changed = 0;
                int old_mode = g_mode;

                switch (g_mode) {
                /* ── GLOBAL: mode-switch commands only ── */
                case MODE_GLOBAL:
                    switch (v) {
                    case VOICE_TO_TEMP:   g_mode = MODE_TEMP;   mode_changed=1; break;
                    case VOICE_TO_MANUAL: g_mode = MODE_MANUAL; mode_changed=1; break;
                    case VOICE_TO_SMART:  g_mode = MODE_SMART;  mode_changed=1; break;
                    case VOICE_TO_VOICE:  g_mode = MODE_VOICE;  mode_changed=1; break;
                    case VOICE_EXIT_TEMP:   g_mode = MODE_TEMP;   mode_changed=1; break;
                    case VOICE_EXIT_MANUAL: g_mode = MODE_MANUAL; mode_changed=1; break;
                    case VOICE_EXIT_SMART:  g_mode = MODE_SMART;  mode_changed=1; break;
                    case VOICE_EXIT_VOICE:  g_mode = MODE_VOICE;  mode_changed=1; break;
                    } break;

                /* ── SMART: speed cmds + exit ── */
                case MODE_SMART:
                    if (v == VOICE_EXIT_SMART) {
                        g_mode = MODE_GLOBAL; mode_changed = 1;
                    } else {
                        switch (v) {
                        case VOICE_ON:   level=1; lvl_changed=1; break;
                        case VOICE_OFF:  level=0; lvl_changed=1; break;
                        case VOICE_STOP: level=0; lvl_changed=1; break;
                        case VOICE_UP:   if(level<3) level++; lvl_changed=1; break;
                        case VOICE_DOWN: if(level>0) level--; lvl_changed=1; break;
                        case VOICE_GEAR1:level=1; lvl_changed=1; break;
                        case VOICE_GEAR2:level=2; lvl_changed=1; break;
                        case VOICE_GEAR3:level=3; lvl_changed=1; break;
                        }
                    } break;

                /* ── VOICE: speed cmds + exit ── */
                case MODE_VOICE:
                    if (v == VOICE_EXIT_VOICE) {
                        g_mode = MODE_GLOBAL; mode_changed = 1;
                    } else {
                        switch (v) {
                        case VOICE_ON:   level=1; lvl_changed=1; break;
                        case VOICE_OFF:  level=0; lvl_changed=1; break;
                        case VOICE_STOP: level=0; lvl_changed=1; break;
                        case VOICE_UP:   if(level<3) level++; lvl_changed=1; break;
                        case VOICE_DOWN: if(level>0) level--; lvl_changed=1; break;
                        case VOICE_GEAR1:level=1; lvl_changed=1; break;
                        case VOICE_GEAR2:level=2; lvl_changed=1; break;
                        case VOICE_GEAR3:level=3; lvl_changed=1; break;
                        }
                    } break;

                /* ── TEMP: only exit command works ── */
                case MODE_TEMP:
                    if (v == VOICE_EXIT_TEMP) {
                        g_mode = MODE_GLOBAL; mode_changed = 1;
                    } break;

                /* ── MANUAL: only exit command works ── */
                case MODE_MANUAL:
                    if (v == VOICE_EXIT_MANUAL) {
                        g_mode = MODE_GLOBAL; mode_changed = 1;
                    } break;
                }

                if (lvl_changed) {
                    pwm_set(duty[level]);
                    rt_pin_write(PIN_LED_R, (level==0) ? PIN_HIGH : PIN_LOW);
                    /* Remember gear for all modes except Temp */
                    if (g_mode != MODE_TEMP)
                        gear_memory[g_mode] = level;
                    /* Smart: sync hysteresis + 3s grace so temp won't override */
                    if (g_mode == MODE_SMART) {
                        temp_level = level;
                        voice_grace = 1500;
                    }
                }
                if (mode_changed) {
                    gear_memory[old_mode] = level;  /* save old mode's gear */
                    if (g_mode == MODE_TEMP || g_mode == MODE_SMART) {
                        temp_level = temp_to_speed(g_sensor_temp, -1);  /* reset hysteresis */
                        level = temp_level;  /* temp command: align fan to temp */
                        pwm_set(duty[level]);
                        rt_pin_write(PIN_LED_R, (level==0) ? PIN_HIGH : PIN_LOW);
                        voice_grace = 0;
                    } else if (gear_memory[g_mode] >= 0) {
                        level = gear_memory[g_mode];
                    } else {
                        level = 0;
                    }
                    pwm_set(duty[level]);
                    rt_pin_write(PIN_LED_R, (level==0) ? PIN_HIGH : PIN_LOW);
                }
                if (lvl_changed || mode_changed) {
                    if (mode_changed) lcd_update_control(ld_ok);
                    lcd_update_status(level);
                    rt_kprintf("[VOICE] mode=%s cmd=%d → level %d\n",
                               mode_name[old_mode], v, level);
                    /* mode-switch: short cooldown so speed cmds work right after */
                    voice_cooldown = mode_changed ? 5 : 250;
                } else {
                    /* ignored command (e.g. speed cmd in Global) — quick restart */
                    voice_cooldown = 5;    /* 10ms, non-blocking */
                }
            }
        }

        /* ---- LEFT key: manual speed cycle (Smart/Manual) ---- */
        {
            static int lt_debounce = 0, lt_done = 0;
            int k0 = rt_pin_read(PIN_KEY0);
            int left_ok = (g_mode == MODE_MANUAL || g_mode == MODE_SMART);

            if (!left_ok) {
                lt_debounce = 0; lt_done = 0;
            } else if (k0 == PIN_LOW) {
                if (lt_debounce < 3) lt_debounce++;
            } else {
                if (lt_debounce >= 3 && !lt_done) {
                    lt_done = 1;
                    level = (level + 1) % 4;
                    pwm_set(duty[level]);
                    rt_pin_write(PIN_LED_R, (level == 0) ? PIN_HIGH : PIN_LOW);
                    /* Remember gear for both Smart and Manual */
                    gear_memory[g_mode] = level;
                    /* Smart: sync hysteresis + 3s grace */
                    if (g_mode == MODE_SMART) {
                        temp_level = level;
                        voice_grace = 1500;
                    }
                    lcd_update_status(level);
                }
                lt_debounce = 0;
                lt_done = 0;
            }
        }

        /* KEY_UP not used */

        /* ---- RIGHT: timer (disabled in Global mode) ---- */
        {
            static int rt_debounce, rt_hold;
            int kr = rt_pin_read(PIN_KEY_RIGHT);

            if (g_mode == MODE_GLOBAL) {
                rt_debounce = 0; rt_hold = 0;
            } else if (kr == PIN_LOW) {
                if (rt_debounce < 3) rt_debounce++;
                else rt_hold++;  /* count hold duration after debounce */
            } else {
                /* released: short press if hold < 375 ticks (~0.75s) */
                if (rt_debounce >= 3 && rt_hold > 0) {
                    if (rt_hold >= 375) {
                        /* long press → cancel */
                        timer_on = 0;
                        lcd_update_timer_digits(0, 0);
                    } else {
                        /* short press → cycle preset */
                        static int preset;
                        preset = (preset + 1) % TIMER_NUM;
                        if (preset == 0) timer_on = 0;
                        else { timer_on = 1; timer_left = timer_presets[preset];
                               timer_tick = rt_tick_get(); }
                        lcd_update_timer_digits(timer_on, timer_left);
                    }
                }
                rt_debounce = 0; rt_hold = 0;
            }
        }

        /* ---- Timer countdown ---- */
        if (timer_on) {
            if (rt_tick_get() - timer_tick >= RT_TICK_PER_SECOND) {
                timer_tick = rt_tick_get();
                if (timer_left > 0) {
                    timer_left--;
                    lcd_update_timer_digits(1, timer_left);
                }
                if (timer_left == 0) {
                    timer_on   = 0;
                    g_mode     = MODE_GLOBAL;
                    level      = 0;
                    temp_level = -1;
                    pwm_set(0);
                    rt_pin_write(PIN_LED_R, PIN_HIGH);
                    voice_grace = 0;
                    lcd_refresh_all(level, ld_ok);
                }
            }
        }

        rt_thread_mdelay(2);
    }
    return 0;
}
