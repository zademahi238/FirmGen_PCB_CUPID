// =====================================================================================
//  main.c: SMART INVENTORY STATION firmware, everything in ONE file (GLYPH C5 / ESP32-C5, ESP-IDF)
// =====================================================================================
//
//  SW1 SORT   -> sends "1"   sorter motor ON (soft start, auto-stop after 10 min)
//  SW2 ISSUE  -> sends "2"   motor OFF, scale weighing
//  SW3 RETURN -> sends "3"   motor OFF, scale weighing
//  Hold SW2 or SW3 for 1.5 s = ZERO the scale (tray must be empty).
//
//  OLED: mode on top, the weight in big digits (SORT shows the motor instead).
//  LEDs: blue = SORT, green = ISSUE, amber = RETURN, dim white = ready. The laptop can override.
//  Buzzer: beeps on every mode change.
//
//  Station -> laptop (USB serial, 115200):
//     "1" / "2" / "3"   button pressed
//     "W 52.3"          settled weight in grams (sent whenever it is STABLE and has changed, or every 1 s)
//  Laptop -> station (one command per line):
//     1 / 2 / 3         set the mode
//     LED r g b         all 5 LEDs one colour (0-255)
//     BEEP              short beep
//     MSG text          text on the OLED bottom line (21 characters max)
//     z                 zero (tray empty)          t   tare a container        u   clear tare
//     c 120            add a calibration point     p   print calibration       r   raw X/Y/Z
//     SCAN              print where the OLED and magnetometer were found
//
//  Works with inventory_ml.py (reads 1/2/3 and "W x") and vision_station.py (reads 1/2/3).
//
// -------------------------------------------------------------------------------------
//  PINS: checked against Nonu.kicad_pcb / Nonu.kicad_sch (Dn = GPIO n, An = GPIO n on this board)
//
//  Net (schematic)  GLYPH pin  Header        GPIO   Used for
//  SDA0 / SCL0      SDA / SCL  J1-2 / J1-1    4 / 5  J3 magnetometer QMC6309 (0x7C), I2C bus 0
//  SDA / SCL        D9 / D8    J1-9 / J1-8    9 / 8  J4 OLED SSD1306 (0x3C), I2C bus 1
//                                                    J5 (2nd magnetometer header) stays EMPTY
//  PWM              D10        J2-7           10     SI2318CDS gate -> sorter motor J8
//  button0          D0         J2-6            0     SW1 SORT
//  button1          SCK        J2-11          23     SW2 ISSUE    (*)
//  button2          MO         J2-12          24     SW3 RETURN   (*)
//  LED              A6         J1-6            6     WS2812B chain D6-D10 (5 LEDs)
//  BUZZER           A3         J1-5            3     BC847 -> buzzer BZ1
//  DSB_DATA         A1         J1-3            1     DS18B20 (not used)
//  RX / TX          RX / TX    J2-14 / J2-15  12/11  console UART (leave free)
//  (*) SCK/MO = 23/24 is the only pair the schematic doesn't spell out. If SW2/SW3 do nothing, check these.
//
//  The magnetometer and the OLED are on SEPARATE buses, so they never clash. Both use software
//  I2C (the same driver scale_calib used to take your calibration). If a device isn't on its
//  pins, the firmware also tries SDA/SCL swapped and the other free header pins, and prints
//  where it found it.
// =====================================================================================

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <fcntl.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/rmt_tx.h"
#include "soc/soc_caps.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

// ================================ 1. PINS ============================================
#define PIN_MAG_SDA     4
#define PIN_MAG_SCL     5
#define PIN_OLED_SDA    9
#define PIN_OLED_SCL    8
#define PIN_MOTOR_PWM   10
#define PIN_BTN_SORT    0
#define PIN_BTN_ISSUE   23
#define PIN_BTN_RETURN  24
#define PIN_LEDS        6
#define LED_COUNT       5
#define PIN_BUZZER      3
// free header pins the device search may try (never motor, buzzer, LEDs, buttons, console, USB)
static const int SEARCH_PINS[] = { 4, 5, 9, 8, 1, 2, 7, 15, 25, 26, 27, 28 };

// ================================ 2. SETTINGS ========================================
#define SORT_DUTY        40      // motor % in SORT (BO motor is 6 V on a 12 V supply: never above 50)
#define MAX_DUTY         50
#define RAMP_STEP_MS     30      // soft start: +1 % every 30 ms
#define SORT_TIMEOUT_MIN 10      // safety: motor stops by itself after 10 min
#define MOTOR_PWM_HZ     20000
#define DEBOUNCE_MS      40
#define ZERO_HOLD_MS     1500    // hold ISSUE / RETURN this long = zero the scale
#define DISPLAY_MS       150
#define WEIGHT_SEND_MS   1000    // resend the settled weight at least this often
#define LED_BRIGHT       40
#define BUZZER_PASSIVE   0       // 1 if the buzzer only clicks (passive type)
#define BUZZER_TONE_HZ   2700
#define RESCAN_MS        3000    // scale missing: look again this often

// ================================ 3. YOUR CALIBRATION (from scale_calib) =============
#define CAL_SIGNAL  1            // 0 = X, 1 = Y, 2 = Z, 3 = B. Y is the only one that rises every step.
static const float CAL_G[] = { 0, 57, 188, 202, 218 };
static const float CAL_X[] = { 10273.89, 10455.31, 12577.23, 12323.11, 13185.65 };
static const float CAL_Y[] = { 1978.16, 1981.57, 2104.03, 2117.61, 2173.27 };
static const float CAL_Z[] = { 2268.29, 2283.52, 2201.98, 2136.00, 2109.57 };
static const float CAL_B[] = { 10705.66, 10883.68, 12940.73, 12684.87, 13529.04 };
#define CAL_N ((int)(sizeof CAL_G / sizeof CAL_G[0]))

#define WINDOW            64     // moving average length (~0.3 s at 200 Hz)
#define BLOCK_SAMPLES     200    // samples for zero / tare / capture (~1 s)
#define SMOOTH_ALPHA      0.15f
#define JUMP_SIGMAS       4.0f
#define JUMP_MIN_G        1.0f
#define ZERO_TOLERANCE_G  30.0f  // boot auto-zero only if the tray reads within ±30 g of empty
#define MAX_NOISE_SD      35.0f
#define CFG_CHECK_PCT     15.0f
#define MAX_POINTS        12

static const char *TAG = "station";
static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

// ================================ 4. FONT (5x7) ======================================
// 5x7 ASCII font, chars 32..126 (space to ~).
// Data from the npm package oled-font-5x7 (MIT License, (c) 2014 Suz Hinton),
// with its non-ASCII glyphs removed and a ~ added.
// Each character = 5 columns. Each byte is one column; bit 0 = top pixel.
#include <stdint.h>

static const uint8_t FONT5X7[95][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, //  
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // !
    {0x00, 0x07, 0x00, 0x07, 0x00}, // "
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // #
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // $
    {0x23, 0x13, 0x08, 0x64, 0x62}, // %
    {0x36, 0x49, 0x55, 0x22, 0x50}, // &
    {0x00, 0x05, 0x03, 0x00, 0x00}, // '
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // (
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // )
    {0x08, 0x2A, 0x1C, 0x2A, 0x08}, // *
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // +
    {0x00, 0x50, 0x30, 0x00, 0x00}, // ,
    {0x08, 0x08, 0x08, 0x08, 0x08}, // -
    {0x00, 0x60, 0x60, 0x00, 0x00}, // .
    {0x20, 0x10, 0x08, 0x04, 0x02}, // /
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 0
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // 1
    {0x42, 0x61, 0x51, 0x49, 0x46}, // 2
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // 3
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // 4
    {0x27, 0x45, 0x45, 0x45, 0x39}, // 5
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 6
    {0x01, 0x71, 0x09, 0x05, 0x03}, // 7
    {0x36, 0x49, 0x49, 0x49, 0x36}, // 8
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // 9
    {0x00, 0x36, 0x36, 0x00, 0x00}, // :
    {0x00, 0x56, 0x36, 0x00, 0x00}, // ;
    {0x00, 0x08, 0x14, 0x22, 0x41}, // <
    {0x14, 0x14, 0x14, 0x14, 0x14}, // =
    {0x41, 0x22, 0x14, 0x08, 0x00}, // >
    {0x02, 0x01, 0x51, 0x09, 0x06}, // ?
    {0x32, 0x49, 0x79, 0x41, 0x3E}, // @
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // A
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // B
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // C
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // D
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // E
    {0x7F, 0x09, 0x09, 0x01, 0x01}, // F
    {0x3E, 0x41, 0x41, 0x51, 0x32}, // G
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // H
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // I
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // J
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // K
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // L
    {0x7F, 0x02, 0x04, 0x02, 0x7F}, // M
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // N
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // O
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // P
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // Q
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // R
    {0x46, 0x49, 0x49, 0x49, 0x31}, // S
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // T
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // U
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // V
    {0x7F, 0x20, 0x18, 0x20, 0x7F}, // W
    {0x63, 0x14, 0x08, 0x14, 0x63}, // X
    {0x03, 0x04, 0x78, 0x04, 0x03}, // Y
    {0x61, 0x51, 0x49, 0x45, 0x43}, // Z
    {0x00, 0x00, 0x7F, 0x41, 0x41}, // [
    {0x02, 0x04, 0x08, 0x10, 0x20}, // backslash
    {0x41, 0x41, 0x7F, 0x00, 0x00}, // ]
    {0x04, 0x02, 0x01, 0x02, 0x04}, // ^
    {0x40, 0x40, 0x40, 0x40, 0x40}, // _
    {0x00, 0x01, 0x02, 0x04, 0x00}, // `
    {0x20, 0x54, 0x54, 0x54, 0x78}, // a
    {0x7F, 0x48, 0x44, 0x44, 0x38}, // b
    {0x38, 0x44, 0x44, 0x44, 0x20}, // c
    {0x38, 0x44, 0x44, 0x48, 0x7F}, // d
    {0x38, 0x54, 0x54, 0x54, 0x18}, // e
    {0x08, 0x7E, 0x09, 0x01, 0x02}, // f
    {0x08, 0x14, 0x54, 0x54, 0x3C}, // g
    {0x7F, 0x08, 0x04, 0x04, 0x78}, // h
    {0x00, 0x44, 0x7D, 0x40, 0x00}, // i
    {0x20, 0x40, 0x44, 0x3D, 0x00}, // j
    {0x00, 0x7F, 0x10, 0x28, 0x44}, // k
    {0x00, 0x41, 0x7F, 0x40, 0x00}, // l
    {0x7C, 0x04, 0x18, 0x04, 0x78}, // m
    {0x7C, 0x08, 0x04, 0x04, 0x78}, // n
    {0x38, 0x44, 0x44, 0x44, 0x38}, // o
    {0x7C, 0x14, 0x14, 0x14, 0x08}, // p
    {0x08, 0x14, 0x14, 0x18, 0x7C}, // q
    {0x7C, 0x08, 0x04, 0x04, 0x08}, // r
    {0x48, 0x54, 0x54, 0x54, 0x20}, // s
    {0x04, 0x3F, 0x44, 0x40, 0x20}, // t
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, // u
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, // v
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, // w
    {0x44, 0x28, 0x10, 0x28, 0x44}, // x
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, // y
    {0x44, 0x64, 0x54, 0x4C, 0x44}, // z
    {0x00, 0x08, 0x36, 0x41, 0x00}, // {
    {0x00, 0x00, 0x7F, 0x00, 0x00}, // |
    {0x00, 0x41, 0x36, 0x08, 0x00}, // }
    {0x08, 0x04, 0x08, 0x10, 0x08}, // ~
};

// ================================ 5. SOFTWARE I2C ====================================
typedef struct { int sda, scl; } swi2c_t;
static inline void i2c_dly(void) { esp_rom_delay_us(3); }
#define SDA(v) gpio_set_level(b->sda, v)
#define SCL(v) gpio_set_level(b->scl, v)
static void i2c_start(const swi2c_t *b) { SDA(1); SCL(1); i2c_dly(); SDA(0); i2c_dly(); SCL(0); i2c_dly(); }
static void i2c_stop(const swi2c_t *b)  { SDA(0); i2c_dly(); SCL(1); i2c_dly(); SDA(1); i2c_dly(); }

static bool i2c_wr(const swi2c_t *b, uint8_t v)
{
    for (int i = 7; i >= 0; i--) { SDA((v >> i) & 1); i2c_dly(); SCL(1); i2c_dly(); SCL(0); }
    SDA(1); i2c_dly(); SCL(1); i2c_dly();
    bool ack = gpio_get_level(b->sda) == 0;
    SCL(0); i2c_dly();
    return ack;
}

static uint8_t i2c_rd(const swi2c_t *b, bool ack)
{
    uint8_t v = 0;
    SDA(1);
    for (int i = 0; i < 8; i++) { i2c_dly(); SCL(1); i2c_dly(); v = (v << 1) | gpio_get_level(b->sda); SCL(0); }
    SDA(ack ? 0 : 1); i2c_dly(); SCL(1); i2c_dly(); SCL(0); SDA(1); i2c_dly();
    return v;
}

static bool i2c_init(const swi2c_t *b)        // false = a line is stuck low
{
    gpio_config_t io = { .pin_bit_mask = (1ULL << b->sda) | (1ULL << b->scl),
                         .mode = GPIO_MODE_INPUT_OUTPUT_OD, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&io);
    SDA(1); SCL(1); i2c_dly();
    for (int i = 0; i < 9 && gpio_get_level(b->sda) == 0; i++) { SCL(0); i2c_dly(); SCL(1); i2c_dly(); }
    i2c_stop(b);
    return gpio_get_level(b->sda) == 1 && gpio_get_level(b->scl) == 1;
}

static bool i2c_probe(const swi2c_t *b, uint8_t a) { i2c_start(b); bool ok = i2c_wr(b, a << 1); i2c_stop(b); return ok; }

static bool i2c_write(const swi2c_t *b, uint8_t a, uint8_t first, const uint8_t *d, int n)
{
    i2c_start(b);
    bool ok = i2c_wr(b, a << 1) && i2c_wr(b, first);
    for (int i = 0; ok && i < n; i++) ok = i2c_wr(b, d[i]);
    i2c_stop(b);
    return ok;
}

static bool i2c_read(const swi2c_t *b, uint8_t a, uint8_t reg, uint8_t *out, int n)
{
    i2c_start(b);
    bool ok = i2c_wr(b, a << 1) && i2c_wr(b, reg);
    if (ok) { i2c_start(b); ok = i2c_wr(b, (a << 1) | 1); }
    for (int i = 0; ok && i < n; i++) out[i] = i2c_rd(b, i < n - 1);
    i2c_stop(b);
    return ok;
}

// ================================ 6. QMC6309 MAGNETOMETER ============================
// Same registers and start-up sequence as the PCBCUPID library / scale_calib, so your calibration matches.
#define QMC_ADDR 0x7C
#define QMC_CHIP_ID 0x00
#define QMC_X_LSB   0x01
#define QMC_STATUS  0x09
#define QMC_CTRL1   0x0A
#define QMC_CTRL2   0x0B
#define CTRL1_BASE  0xD0
#define CTRL2_VALUE 0x03

static swi2c_t mag_bus = { PIN_MAG_SDA, PIN_MAG_SCL };

static bool qmc_w(uint8_t r, uint8_t v) { return i2c_write(&mag_bus, QMC_ADDR, r, &v, 1); }
static bool qmc_r(uint8_t r, uint8_t *o, int n) { return i2c_read(&mag_bus, QMC_ADDR, r, o, n); }

static void qmc_mode(uint8_t m)
{
    qmc_w(QMC_CTRL1, CTRL1_BASE | m);
    qmc_w(QMC_CTRL2, CTRL2_VALUE);
    vTaskDelay(pdMS_TO_TICKS(500));
}

static bool qmc_present(const swi2c_t *b)
{
    uint8_t id = 0;
    return i2c_init(b) && i2c_probe(b, QMC_ADDR) && i2c_read(b, QMC_ADDR, QMC_CHIP_ID, &id, 1) && id == 0x90;
}

static bool qmc_init(void)
{
    uint8_t id = 0;
    if (!qmc_r(QMC_CHIP_ID, &id, 1) || id != 0x90) { ESP_LOGE(TAG, "QMC6309 chip id 0x%02X (want 0x90)", id); return false; }
    qmc_w(QMC_CTRL2, 0x80); vTaskDelay(pdMS_TO_TICKS(20));      // soft reset
    qmc_w(QMC_CTRL2, 0x00); vTaskDelay(pdMS_TO_TICKS(70));
    qmc_mode(0x00); vTaskDelay(pdMS_TO_TICKS(10));              // suspend
    qmc_mode(0x01); vTaskDelay(pdMS_TO_TICKS(10));              // normal
    qmc_mode(0x00); vTaskDelay(pdMS_TO_TICKS(10));              // suspend
    qmc_mode(0x03); vTaskDelay(pdMS_TO_TICKS(500));             // continuous
    uint8_t c1 = 0, c2 = 0;
    qmc_r(QMC_CTRL1, &c1, 1); qmc_r(QMC_CTRL2, &c2, 1);
    ESP_LOGI(TAG, "QMC6309 ready: CTRL1=0x%02X CTRL2=0x%02X", c1, c2);
    return true;
}

static bool qmc_read(int16_t *x, int16_t *y, int16_t *z, int timeout_ms)
{
    uint8_t st = 0;
    for (int w = 0;; w++) {
        if (qmc_r(QMC_STATUS, &st, 1) && (st & 0x01)) break;
        if (w >= timeout_ms) return false;
        vTaskDelay(1);
    }
    if (st & 0x02) return false;                                // overflow
    uint8_t d[6];
    if (!qmc_r(QMC_X_LSB, d, 6)) return false;
    *x = (int16_t)((d[1] << 8) | d[0]);
    *y = (int16_t)((d[3] << 8) | d[2]);
    *z = (int16_t)((d[5] << 8) | d[4]);
    return true;
}

// ================================ 7. OLED SSD1306 128x64 =============================
static swi2c_t oled_bus = { PIN_OLED_SDA, PIN_OLED_SCL };
static uint8_t oled_addr = 0x3C;
static bool oled_ok;
static uint8_t fb[1024];

static bool oled_present(const swi2c_t *b)
{
    if (!i2c_init(b) || i2c_probe(b, 0x01)) return false;       // ACK at 0x01 = stuck line, not a device
    for (uint8_t a = 0x3C; a <= 0x3D; a++) if (i2c_probe(b, a)) { oled_addr = a; return true; }
    return false;
}

static bool oled_init(void)
{
    static const uint8_t cmds[] = { 0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x00,
                                    0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF };
    return i2c_write(&oled_bus, oled_addr, 0x00, cmds, sizeof cmds);
}

static void oled_clear(void) { memset(fb, 0, sizeof fb); }

static void oled_text(int x, int y, const char *s, int sc)
{
    for (; *s; s++, x += 6 * sc) {
        char c = (*s < 32 || *s > 126) ? '?' : *s;
        const uint8_t *g = FONT5X7[c - 32];
        for (int col = 0; col < 5; col++)
            for (int row = 0; row < 7; row++)
                if (g[col] & (1 << row))
                    for (int dx = 0; dx < sc; dx++)
                        for (int dy = 0; dy < sc; dy++) {
                            int px = x + col * sc + dx, py = y + row * sc + dy;
                            if (px >= 0 && px < 128 && py >= 0 && py < 64) fb[px + (py / 8) * 128] |= 1 << (py % 8);
                        }
    }
}

static int oled_width(const char *s, int sc) { int n = strlen(s); return n ? n * 6 * sc - sc : 0; }

static void oled_show(void)
{
    if (!oled_ok) return;
    static const uint8_t win[] = { 0x21, 0, 127, 0x22, 0, 7 };
    i2c_write(&oled_bus, oled_addr, 0x00, win, sizeof win);
    i2c_write(&oled_bus, oled_addr, 0x40, fb, sizeof fb);
}

static void oled_msg(const char *a, const char *b)
{
    oled_clear(); oled_text(0, 16, a, 1); oled_text(0, 36, b, 1); oled_show();
}

// ================================ 8. WS2812B LEDs (RMT) ==============================
static rmt_channel_handle_t led_ch;
static rmt_encoder_handle_t led_enc;
static uint8_t led_buf[LED_COUNT * 3];      // GRB
static bool leds_ok;

static bool leds_init(void)
{
    rmt_tx_channel_config_t cfg = { .gpio_num = PIN_LEDS, .clk_src = RMT_CLK_SRC_DEFAULT, .resolution_hz = 10000000,
                                    .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL, .trans_queue_depth = 4 };
    if (rmt_new_tx_channel(&cfg, &led_ch) != ESP_OK) return false;
    rmt_bytes_encoder_config_t enc = {
        .bit0 = { .level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9 },   // 0.3 us high, 0.9 us low
        .bit1 = { .level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3 },   // 0.9 us high, 0.3 us low
        .flags.msb_first = 1 };
    if (rmt_new_bytes_encoder(&enc, &led_enc) != ESP_OK) return false;
    return rmt_enable(led_ch) == ESP_OK;
}

static void leds_all(uint8_t r, uint8_t g, uint8_t b)
{
    if (!leds_ok) return;
    for (int i = 0; i < LED_COUNT; i++) { led_buf[i * 3] = g; led_buf[i * 3 + 1] = r; led_buf[i * 3 + 2] = b; }
    rmt_transmit_config_t tx = { .loop_count = 0 };
    rmt_transmit(led_ch, led_enc, led_buf, sizeof led_buf, &tx);
    rmt_tx_wait_all_done(led_ch, 100);
}

// ================================ 9. MOTOR (PWM on the MOSFET gate) ==================
static int duty_now = 0, duty_target = 0;
static int64_t last_ramp_ms;

static void motor_init(void)
{
    ledc_timer_config_t t = { .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_10_BIT, .freq_hz = MOTOR_PWM_HZ, .clk_cfg = LEDC_AUTO_CLK };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c = { .gpio_num = PIN_MOTOR_PWM, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0 };
    ESP_ERROR_CHECK(ledc_channel_config(&c));                    // starts OFF
}

static void motor_apply(int pct)
{
    if (pct < 0) pct = 0;
    if (pct > MAX_DUTY) pct = MAX_DUTY;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 1023 * pct / 100);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    duty_now = pct;
}

static void motor_update(void)
{
    if (duty_target == 0 && duty_now != 0) { motor_apply(0); return; }     // stop at once
    if (duty_now < duty_target && now_ms() - last_ramp_ms >= RAMP_STEP_MS) { motor_apply(duty_now + 1); last_ramp_ms = now_ms(); }
}

// ================================ 10. BUZZER =========================================
static int64_t beep_until_ms;

static void buzzer_init(void)
{
#if BUZZER_PASSIVE
    ledc_timer_config_t t = { .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_1,
        .duty_resolution = LEDC_TIMER_10_BIT, .freq_hz = BUZZER_TONE_HZ, .clk_cfg = LEDC_AUTO_CLK };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c = { .gpio_num = PIN_BUZZER, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1, .timer_sel = LEDC_TIMER_1, .duty = 0, .hpoint = 0 };
    ESP_ERROR_CHECK(ledc_channel_config(&c));
#else
    gpio_config_t io = { .pin_bit_mask = 1ULL << PIN_BUZZER, .mode = GPIO_MODE_OUTPUT };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(PIN_BUZZER, 0);
#endif
}

static void buzzer_set(bool on)
{
#if BUZZER_PASSIVE
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, on ? 512 : 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
#else
    gpio_set_level(PIN_BUZZER, on);
#endif
}

static void beep(int ms) { buzzer_set(true); beep_until_ms = now_ms() + ms; }
static void buzzer_update(void) { if (beep_until_ms && now_ms() >= beep_until_ms) { buzzer_set(false); beep_until_ms = 0; } }

// ================================ 11. SCALE (your mag_scale_v2 pipeline) =============
static bool scale_ok;
static float calG[MAX_POINTS], calS[MAX_POINTS]; static int calCount;
static float useG[MAX_POINTS], useS[MAX_POINTS]; static int useCount;
static float zeroRefS, slope0 = 1, zeroOffset, tareGrams;
static float ring[WINDOW]; static int ringIdx, ringFill;
static float shownS = NAN, lastSD;
static int16_t lastX, lastY, lastZ;
// latest result, used by the screen and sent to the laptop
static float w_net, w_noiseG; static bool w_stable, w_noisy, w_extrap, w_valid; static int w_dec;

static float pickSignal(int16_t x, int16_t y, int16_t z)
{
    switch (CAL_SIGNAL) {
    case 0: return x;
    case 1: return y;
    case 2: return z;
    default: return sqrtf((float)x * x + (float)y * y + (float)z * z);
    }
}

static bool readSignal(float *s)
{
    int16_t x, y, z;
    if (!qmc_read(&x, &y, &z, 50)) return false;
    lastX = x; lastY = y; lastZ = z;
    *s = pickSignal(x, y, z);
    return true;
}

static bool blockAverage(int n, float *mean, float *sd, float *mx, float *my, float *mz)
{
    double sum = 0, sq = 0, sx = 0, sy = 0, sz = 0; int got = 0;
    for (int i = 0; i < n; i++) {
        float s;
        if (readSignal(&s)) { sum += s; sq += (double)s * s; sx += lastX; sy += lastY; sz += lastZ; got++; }
    }
    if (got < n / 2) return false;
    double m = sum / got, var = sq / got - m * m;
    if (mean) *mean = m;
    if (sd) *sd = sqrt(var > 0 ? var : 0);
    if (mx) *mx = sx / got;
    if (my) *my = sy / got;
    if (mz) *mz = sz / got;
    return true;
}

static void setPoint(float g, float s)
{
    for (int i = 0; i < calCount; i++) if (fabsf(calG[i] - g) < 0.01f) { calS[i] = s; return; }
    if (calCount < MAX_POINTS) { calG[calCount] = g; calS[calCount] = s; calCount++; }
}

static void buildUseTable(void)
{
    for (int i = 1; i < calCount; i++) {                    // sort by grams
        float g = calG[i], s = calS[i]; int j = i - 1;
        while (j >= 0 && calG[j] > g) { calG[j + 1] = calG[j]; calS[j + 1] = calS[j]; j--; }
        calG[j + 1] = g; calS[j + 1] = s;
    }
    zeroRefS = calS[0];
    for (int i = 0; i < calCount; i++) if (fabsf(calG[i]) < 0.01f) zeroRefS = calS[i];
    float dir = calS[calCount - 1] > calS[0] ? 1.0f : -1.0f;
    useG[0] = calG[0]; useS[0] = calS[0]; useCount = 1;
    for (int i = 1; i < calCount; i++) {
        if ((calS[i] - useS[useCount - 1]) * dir > 0) { useG[useCount] = calG[i]; useS[useCount] = calS[i]; useCount++; }
        else ESP_LOGW(TAG, "%.1f g point (signal %.2f) goes the wrong way -> ignored", calG[i], calS[i]);
    }
    slope0 = useCount >= 2 ? fabsf(useS[1] - useS[0]) / (useG[1] - useG[0]) : 1.0f;
    if (slope0 < 1e-6f) slope0 = 1e-6f;
}

static void printTable(void)
{
    printf("---- calibration, signal %c ----\nCAL_G = {", "XYZB"[CAL_SIGNAL]);
    for (int i = 0; i < calCount; i++) printf(" %.2f%s", calG[i], i < calCount - 1 ? "," : "");
    printf(" }\nsignal = {");
    for (int i = 0; i < calCount; i++) printf(" %.2f%s", calS[i], i < calCount - 1 ? "," : "");
    printf(" }\n");
    for (int i = 0; i + 1 < useCount; i++)
        printf("  %6.1f -> %6.1f g : %.3f counts per gram\n", useG[i], useG[i + 1], (useS[i + 1] - useS[i]) / (useG[i + 1] - useG[i]));
    printf("using %d of %d points, zero drift %.2f, tare %.1f g\n", useCount, calCount, zeroOffset, tareGrams);
}

static float signalToGrams(float s)
{
    float dir = useS[useCount - 1] > useS[0] ? 1.0f : -1.0f;
    int seg = useCount - 2;
    for (int i = 0; i < useCount - 1; i++) if (s * dir <= useS[i + 1] * dir) { seg = i; break; }
    return useG[seg] + (s - useS[seg]) * (useG[seg + 1] - useG[seg]) / (useS[seg + 1] - useS[seg]);
}

static float countsPerGramAt(float g)
{
    int seg = useCount - 2;
    for (int i = 0; i < useCount - 1; i++) if (g <= useG[i + 1]) { seg = i; break; }
    float k = fabsf(useS[seg + 1] - useS[seg]) / (useG[seg + 1] - useG[seg]);
    return k > 1e-6f ? k : 1e-6f;
}

static bool doZero(bool checkTolerance)
{
    float mean, sd;
    if (!blockAverage(BLOCK_SAMPLES, &mean, &sd, NULL, NULL, NULL)) { ESP_LOGE(TAG, "zero: read error"); return false; }
    if (sd > MAX_NOISE_SD) { ESP_LOGW(TAG, "zero refused: too noisy (sd=%.1f)", sd); return false; }
    float tol = ZERO_TOLERANCE_G * slope0;
    if (checkTolerance && fabsf(mean - zeroRefS) > tol) {
        ESP_LOGW(TAG, "tray doesn't look empty: signal %.2f, expected %.2f +-%.2f", mean, zeroRefS, tol);
        return false;
    }
    zeroOffset = mean - zeroRefS; tareGrams = 0; shownS = mean; ringFill = 0;
    ESP_LOGI(TAG, "zeroed: signal %.2f, drift %.2f, sd %.2f", mean, zeroOffset, sd);
    return true;
}

static void doTare(void)
{
    float mean, sd;
    if (!blockAverage(BLOCK_SAMPLES, &mean, &sd, NULL, NULL, NULL) || sd > MAX_NOISE_SD) { printf("tare failed (read error or too noisy)\n"); return; }
    tareGrams = signalToGrams(mean - zeroOffset); shownS = mean; ringFill = 0;
    printf("tared: container = %.1f g\n", tareGrams);
}

static void configCheck(void)            // empty tray should read like it did on calibration day
{
    float mx, my, mz;
    if (!blockAverage(100, NULL, NULL, &mx, &my, &mz)) return;
    float ex[3] = { CAL_X[0], CAL_Y[0], CAL_Z[0] }, got[3] = { mx, my, mz };
    bool ok = true;
    for (int i = 0; i < 3; i++) {
        float pct = 100.0f * fabsf(got[i] - ex[i]) / fabsf(ex[i]);
        printf("  axis %c: now %.1f, calibration %.1f (%.1f %% off)\n", "XYZ"[i], got[i], ex[i], pct);
        if (pct > CFG_CHECK_PCT) ok = false;
    }
    if (!ok) { ESP_LOGW(TAG, "empty tray doesn't match calibration: tray not empty, or the sensor/magnet moved"); oled_msg("CAL MISMATCH?", "see serial log"); vTaskDelay(pdMS_TO_TICKS(2500)); }
}

static void scale_sample(void)
{
    float s;
    if (readSignal(&s)) { ring[ringIdx] = s; ringIdx = (ringIdx + 1) % WINDOW; if (ringFill < WINDOW) ringFill++; }
}

static void scale_compute(void)
{
    if (ringFill == 0) return;
    float sum = 0, sq = 0;
    for (int i = 0; i < ringFill; i++) { sum += ring[i]; sq += ring[i] * ring[i]; }
    float mean = sum / ringFill, var = sq / ringFill - mean * mean;
    lastSD = sqrtf(var > 0 ? var : 0);
    float avgNoise = lastSD / sqrtf((float)ringFill);

    float k = countsPerGramAt(isnan(shownS) ? 0 : signalToGrams(shownS - zeroOffset));
    if (isnan(shownS)) shownS = mean;
    float diff = mean - shownS;
    bool big = fabsf(diff) > JUMP_SIGMAS * avgNoise + JUMP_MIN_G * k;
    if (big) shownS = mean; else shownS += SMOOTH_ALPHA * diff;

    w_noisy  = lastSD > MAX_NOISE_SD;
    w_stable = !big && !w_noisy && fabsf(diff) < 2.0f * avgNoise + 0.3f * k;
    float total = signalToGrams(shownS - zeroOffset);
    w_net = total - tareGrams;
    w_noiseG = avgNoise / k;
    w_dec = w_noiseG < 0.3f ? 1 : 0;
    if (fabsf(w_net) < (w_dec ? 0.05f : 0.5f)) w_net = 0;
    w_extrap = total > useG[useCount - 1] * 1.05f;
    w_valid = true;
}

static bool scale_command(const char *s)
{
    if (!strcmp(s, "z")) { oled_msg("Zeroing...", "tray must be EMPTY"); doZero(false); }
    else if (!strcmp(s, "t")) { oled_msg("Taring...", "don't touch"); doTare(); }
    else if (!strcmp(s, "u")) { tareGrams = 0; printf("tare cleared\n"); }
    else if (!strncmp(s, "c ", 2)) {
        float g = atof(s + 2), mean, sd;
        oled_msg("Capturing point", "don't touch");
        if (blockAverage(BLOCK_SAMPLES, &mean, &sd, NULL, NULL, NULL) && sd <= MAX_NOISE_SD) {
            setPoint(g, mean - zeroOffset); buildUseTable();
            printf("captured %.2f g at signal %.2f (sd %.2f)\n", g, mean - zeroOffset, sd);
            printTable();
        } else printf("capture failed (read error or too noisy)\n");
    }
    else if (!strcmp(s, "p")) printTable();
    else if (!strcmp(s, "r")) printf("X=%d Y=%d Z=%d  signal=%.2f  filtered=%.2f  sd=%.2f\n",
                                     lastX, lastY, lastZ, pickSignal(lastX, lastY, lastZ), shownS, lastSD);
    else return false;
    return true;
}

// ================================ 12. FINDING THE I2C DEVICES ========================
// PCB pins first, then SDA/SCL swapped, then every pair of free header pins.
static bool find_bus(swi2c_t *bus, bool (*ok)(const swi2c_t *))
{
    swi2c_t t = *bus;
    if (ok(&t)) return true;
    t = (swi2c_t){ bus->scl, bus->sda };
    if (ok(&t)) { *bus = t; return true; }
    const int n = sizeof SEARCH_PINS / sizeof SEARCH_PINS[0];
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++) {
            if (i == j) continue;
            t = (swi2c_t){ SEARCH_PINS[i], SEARCH_PINS[j] };
            if (ok(&t)) { *bus = t; return true; }
        }
    return false;
}

static void report(const char *what, const swi2c_t *b, bool found)
{
    if (!found) { ESP_LOGE(TAG, "%s NOT FOUND on any header pin: check 3V3/GND and the cable", what); return; }
    printf("%s on SDA=GPIO%d SCL=GPIO%d, bus devices:", what, b->sda, b->scl);
    for (int a = 0x08; a < 0x78; a++) if (i2c_probe(b, a)) printf(" 0x%02X", a);
    printf("\n");
}

static bool start_scale(void)
{
    if (!find_bus(&mag_bus, qmc_present) || !qmc_init()) return false;
    calCount = 0;
    const float *src = CAL_SIGNAL == 0 ? CAL_X : CAL_SIGNAL == 1 ? CAL_Y : CAL_SIGNAL == 2 ? CAL_Z : CAL_B;
    for (int i = 0; i < CAL_N; i++) setPoint(CAL_G[i], src[i]);
    buildUseTable();
    printTable();
    oled_msg("Checking scale...", "keep tray EMPTY");
    vTaskDelay(pdMS_TO_TICKS(500));
    configCheck();
    oled_msg("Zeroing...", "keep tray EMPTY");
    bool z = false;
    for (int a = 0; a < 3 && !z; a++) z = doZero(true);
    if (!z) { oled_msg("Not zeroed!", "empty tray, hold SW2"); vTaskDelay(pdMS_TO_TICKS(2000)); }
    return true;
}

// ================================ 13. MODES ==========================================
typedef enum { MODE_IDLE = 0, MODE_SORT, MODE_ISSUE, MODE_RETURN } station_mode_t;
static const char *MODE_NAME[] = { "READY", "SORT", "ISSUE", "RETURN" };
static station_mode_t mode = MODE_IDLE;
static int64_t mode_since_ms;
static char msg[22] = "press a mode button";

static void leds_mode(void)
{
    const uint8_t L = LED_BRIGHT;
    switch (mode) {
    case MODE_SORT:   leds_all(0, 0, L); break;          // blue
    case MODE_ISSUE:  leds_all(0, L, 0); break;          // green
    case MODE_RETURN: leds_all(L, L / 2, 0); break;      // amber
    default:          leds_all(L / 4, L / 4, L / 4);     // dim white
    }
}

static void set_mode(station_mode_t m, bool tell_laptop)
{
    mode = m;
    mode_since_ms = now_ms();
    if (tell_laptop) { printf("%d\n", (int)m); fflush(stdout); }   // "1" / "2" / "3"
    duty_target = m == MODE_SORT ? SORT_DUTY : 0;                    // motor only in SORT
    msg[0] = 0;
    leds_mode();
    beep(m == MODE_SORT ? 120 : 60);
}

// ================================ 14. BUTTONS (active low, pull-ups) =================
typedef struct { int pin; station_mode_t mode; bool last, stable, held_done; int64_t changed; } button_t;
static button_t buttons[] = {
    { PIN_BTN_SORT,   MODE_SORT,   true, true, false, 0 },
    { PIN_BTN_ISSUE,  MODE_ISSUE,  true, true, false, 0 },
    { PIN_BTN_RETURN, MODE_RETURN, true, true, false, 0 },
};
#define N_BTN (int)(sizeof buttons / sizeof buttons[0])

static void buttons_init(void)
{
    gpio_config_t io = { .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    for (int i = 0; i < N_BTN; i++) io.pin_bit_mask |= 1ULL << buttons[i].pin;
    ESP_ERROR_CHECK(gpio_config(&io));
    for (int i = 0; i < N_BTN; i++) { buttons[i].last = buttons[i].stable = gpio_get_level(buttons[i].pin); buttons[i].changed = now_ms(); }
}

static void buttons_poll(void)
{
    for (int i = 0; i < N_BTN; i++) {
        button_t *b = &buttons[i];
        bool r = gpio_get_level(b->pin);
        if (r != b->last) { b->last = r; b->changed = now_ms(); }
        if (now_ms() - b->changed >= DEBOUNCE_MS && r != b->stable) {
            b->stable = r;
            if (r == 0) { set_mode(b->mode, true); b->held_done = false; }
        }
        if (b->stable == 0 && !b->held_done && b->mode != MODE_SORT && scale_ok && now_ms() - b->changed >= ZERO_HOLD_MS) {
            b->held_done = true;                           // held: zero the scale
            beep(40);
            scale_command("z");
            snprintf(msg, sizeof msg, "zeroed");
            beep(150);
        }
    }
}

// ================================ 15. COMMANDS FROM THE LAPTOP =======================
static char line[48];
static int line_len;

static void run_command(char *s)
{
    if (!strcmp(s, "1")) set_mode(MODE_SORT, false);
    else if (!strcmp(s, "2")) set_mode(MODE_ISSUE, false);
    else if (!strcmp(s, "3")) set_mode(MODE_RETURN, false);
    else if (!strncmp(s, "LED ", 4)) { int r, g, b; if (sscanf(s + 4, "%d %d %d", &r, &g, &b) == 3) leds_all(r & 255, g & 255, b & 255); }
    else if (!strcmp(s, "BEEP")) beep(80);
    else if (!strncmp(s, "MSG ", 4)) snprintf(msg, sizeof msg, "%s", s + 4);
    else if (!strcmp(s, "SCAN")) { report("OLED", &oled_bus, oled_ok); report("magnetometer", &mag_bus, scale_ok); }
    else if (scale_ok && scale_command(s)) {}
    else printf("unknown command '%s'\n", s);
}

static void poll_serial(void)
{
    int ch;
    while ((ch = getchar()) != EOF) {
        if (ch == '\r' || ch == '\n') { line[line_len] = 0; if (line_len) run_command(line); line_len = 0; }
        else if (line_len < (int)sizeof line - 1) line[line_len++] = (char)ch;
    }
}

// ================================ 16. SCREEN =========================================
static void draw(void)
{
    char buf[32];
    oled_clear();
    oled_text(0, 0, MODE_NAME[mode], 1);
    if (mode == MODE_SORT) {
        snprintf(buf, sizeof buf, "%d%%", duty_now);
        oled_text(0, 16, "SORTING", 2);
        oled_text(128 - oled_width(buf, 2), 16, buf, 2);
        int left = SORT_TIMEOUT_MIN * 60 - (int)((now_ms() - mode_since_ms) / 1000);
        if (left < 0) left = 0;
        snprintf(buf, sizeof buf, "auto-stop %d:%02d", left / 60, left % 60);
        oled_text(0, 36, buf, 1);
        if (w_valid) { snprintf(buf, sizeof buf, "scale %.0f g", w_net); oled_text(0, 46, buf, 1); }
    } else if (!scale_ok) {
        oled_text(0, 20, "SCALE NOT FOUND", 1);
        oled_text(0, 32, "check J3, see log", 1);
    } else if (w_valid) {
        const char *st = w_noisy ? "NOISY" : (w_stable ? "STABLE" : "...");
        oled_text(128 - oled_width(st, 1), 0, st, 1);
        snprintf(buf, sizeof buf, "%.*f", w_dec, w_net);
        oled_text(112 - oled_width(buf, 3), 14, buf, 3);
        oled_text(117, 21, "g", 2);
        snprintf(buf, sizeof buf, "+-%.1fg%s%s", w_noiseG, w_extrap ? " >CAL" : "", tareGrams != 0 ? " NET" : "");
        oled_text(0, 42, buf, 1);
    }
    oled_text(0, 56, msg, 1);
    oled_show();
}

// ================================ 17. app_main =======================================
void app_main(void)
{
    setvbuf(stdin, NULL, _IONBF, 0);                       // laptop commands without waiting
    fcntl(fileno(stdin), F_SETFL, O_NONBLOCK);

    motor_init();                                          // first: hold the motor OFF
    buzzer_init();
    leds_ok = leds_init();

    oled_ok = find_bus(&oled_bus, oled_present) && oled_init();
    report("OLED", &oled_bus, oled_ok);
    oled_msg("Inventory station", "starting...");

    scale_ok = start_scale();
    report("magnetometer", &mag_bus, scale_ok);

    buttons_init();
    printf("station ready: oled %s, scale %s, leds %s\n", oled_ok ? "ok" : "NOT FOUND",
           scale_ok ? "ok" : "NOT FOUND", leds_ok ? "ok" : "error");
    set_mode(MODE_IDLE, false);

    int64_t last_draw = 0, last_scan = now_ms(), last_sent_ms = 0;
    float last_sent = NAN;
    for (;;) {
        buttons_poll();
        poll_serial();
        motor_update();
        buzzer_update();

        if (mode == MODE_SORT && duty_target && now_ms() - mode_since_ms > SORT_TIMEOUT_MIN * 60000LL) {
            duty_target = 0;                               // safety stop
            snprintf(msg, sizeof msg, "auto-stopped");
            beep(300);
        }

        if (scale_ok) scale_sample();                      // waits ~5 ms for the next sample
        else {
            vTaskDelay(pdMS_TO_TICKS(5));
            if (now_ms() - last_scan >= RESCAN_MS) {        // plugged in late? look again
                last_scan = now_ms();
                if ((scale_ok = start_scale())) { report("magnetometer", &mag_bus, true); beep(100); }
            }
        }

        if (now_ms() - last_draw >= DISPLAY_MS) {
            last_draw = now_ms();
            if (scale_ok) scale_compute();
            if (w_valid && w_stable && (isnan(last_sent) || fabsf(w_net - last_sent) >= 0.5f || now_ms() - last_sent_ms >= WEIGHT_SEND_MS)) {
                printf("W %.1f\n", w_net);                  // settled weight for the laptop
                fflush(stdout);
                last_sent = w_net; last_sent_ms = now_ms();
            }
            draw();
        }
    }
}
