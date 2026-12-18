/* display_port_st7735.c - the custom 1.8in build: an external 128x160 ST7735S
 * TFT module (the common 1.8" 8-pin SPI module: BLK RS RST CS SC DI GND VCC)
 * on a plain ESP32-S3 dev board, 4-wire SPI, no touch.
 *
 * The panel is native 128x160 portrait; this port drives it in LANDSCAPE
 * (MADCTL 0xA0 -> 160x128) and presents the tank's 448x368 RGB565 frame scaled
 * to 156x128, centred (2 px black at each side). Wiring is in board_pins.h
 * (L18_PIN_*):
 *   VCC 3V3, GND, DI/MOSI 11, SC/SCLK 12, CS 10, RS/DC 9, RST 8, BLK 7.
 *
 * Raw 4-wire SPI (manual CS/DC, CPU polling in 64-byte FIFO pieces, no DMA):
 * the moment a real image (not a repeated solid colour) was sent, DMA/esp_lcd
 * paths produced snow; CPU polling is deterministic. The init sequence is
 * LCDWiki's ST7735S MSP1803/MSP1804 set (1.8" 128x160).
 *
 * No touch, no PMIC, no IMU, no codec, no RTC. The director console and USB
 * serial stay on the native USB port (USB Serial/JTAG). */
#include "display_port.h"
#include "board_pins.h"
#include "tank.h"
#include "render.h"       /* FB_SWAP16: the firmware frame is stored in panel byte order (PT_FB_SWAP=1) */
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

#define LCD_HOST          SPI2_HOST
#define LCD_W             160                       /* landscape after MADCTL 0xA0 */
#define LCD_H             128
#define IMG_W             156                       /* 448x368 fit to 128 high: 155.8 -> 156 */
#define IMG_X0            ((LCD_W - IMG_W) / 2)     /* 2 px black bars left/right */
#define LCD_BPP           16                        /* RGB565 */
#define LCD_PIX_BYTES     2
#define CHUNK_ROWS        16
#define CHUNK_BYTES       (LCD_W * CHUNK_ROWS * LCD_PIX_BYTES)
#define SPI_PCLK_HZ       (20 * 1000 * 1000)        /* 20 MHz first; 40 MHz only if the dupont wires stay clean */
#define SPI_TX_CHUNK      64                        /* control/param CPU pieces (SPI FIFO 64 bytes) */
#define BL_PWM_HZ         20000
#define BL_PWM_BITS       8
#define BL_PWM_MAX        ((1 << BL_PWM_BITS) - 1)

static const char *TAG = "display";
static spi_device_handle_t s_spi;
static uint8_t *s_chunk;                           /* CHUNK_ROWS rows, RGB565 big-endian, internal RAM */
static bool s_up;
static bool s_inverted;
static uint8_t s_brightness = 0xFF;
static bool s_bl_inited;
static int64_t s_prof_acc_us;
static uint32_t s_frames;
static uint32_t s_frame_no;
static int s_test_mode;
static int64_t s_last_report;
static int64_t s_flush_sum_us;
static int64_t s_last_keepalive_us;                /* periodic fast re-config: heals a panel upset by noise/glitches */

/* Centred bilinear resampler tables (448x368 -> 156x128): four source
 * taps per output pixel, precomputed in Q8 fixed point. Sharper and cleaner
 * than the old top-left 2x2 sample, while staying as cheap on the ESP32. */
typedef struct { int16_t i0, i1, f; } bilin_t;
static bilin_t s_bx[IMG_W], s_by[LCD_H];
static bool s_tables_built;

static void build_filter_tables(void)
{
    if (s_tables_built) return;
    for (int dx = 0; dx < IMG_W; dx++) {
        float s = (dx + 0.5f) * (float)TANK_W / (float)IMG_W - 0.5f;
        if (s < 0) s = 0;
        if (s > (float)(TANK_W - 1)) s = (float)(TANK_W - 1);
        int i0 = (int)s, i1 = i0 + 1 < (int)TANK_W ? i0 + 1 : i0;
        int f = (int)((s - (float)i0) * 256.0f + 0.5f);
        if (i0 == i1) f = 0;
        s_bx[dx].i0 = (int16_t)i0; s_bx[dx].i1 = (int16_t)i1; s_bx[dx].f = (int16_t)f;
    }
    for (int dy = 0; dy < LCD_H; dy++) {
        float s = (dy + 0.5f) * (float)TANK_H / (float)LCD_H - 0.5f;
        if (s < 0) s = 0;
        if (s > (float)(TANK_H - 1)) s = (float)(TANK_H - 1);
        int i0 = (int)s, i1 = i0 + 1 < (int)TANK_H ? i0 + 1 : i0;
        int f = (int)((s - (float)i0) * 256.0f + 0.5f);
        if (i0 == i1) f = 0;
        s_by[dy].i0 = (int16_t)i0; s_by[dy].i1 = (int16_t)i1; s_by[dy].f = (int16_t)f;
    }
    s_tables_built = true;
}

/* director `lcdtest [0|1]`: 0 = the tank, 1 = full-screen solid colour cycle
 * (red, green, blue, white, black). */
void display_port_st7735_test(int mode) { s_test_mode = mode; s_frame_no = 0; }

static void backlight_init(void)
{
    if (s_bl_inited) return;
    ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = BL_PWM_BITS,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = BL_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    if (ledc_timer_config(&t) != ESP_OK) { ESP_LOGW(TAG, "backlight timer failed"); return; }
    ledc_channel_config_t c = {
        .gpio_num = L18_PIN_LCD_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    if (ledc_channel_config(&c) != ESP_OK) { ESP_LOGW(TAG, "backlight channel failed"); return; }
    s_bl_inited = true;
}

static void backlight_set(uint8_t level)
{
    if (!s_bl_inited) return;
    uint32_t duty = (uint32_t)level * BL_PWM_MAX / 255;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

void display_port_set_brightness(uint8_t level)
{
    s_brightness = level;
    backlight_set(level);
}
uint8_t display_port_brightness(void) { return s_brightness; }

static inline void cs_low(void)  { gpio_set_level(L18_PIN_LCD_CS, 0); }
static inline void cs_high(void) { gpio_set_level(L18_PIN_LCD_CS, 1); }
static inline void dc_cmd(void)  { gpio_set_level(L18_PIN_LCD_DC, 0); }
static inline void dc_data(void) { gpio_set_level(L18_PIN_LCD_DC, 1); }

/* small control/parameter bytes: CPU TXDATA (<=4 bytes each), no DMA buffers */
static void spi_tx(const void *data, size_t len)
{
    if (!s_spi || !len) return;
    const uint8_t *p = (const uint8_t *)data;
    while (len) {
        size_t n = len > SPI_TX_CHUNK ? SPI_TX_CHUNK : len;
        while (n) {
            size_t k = n > 4 ? 4 : n;
            spi_transaction_t t = { 0 };
            t.flags = SPI_TRANS_USE_TXDATA;
            t.length = k * 8;
            memcpy(t.tx_data, p, k);
            esp_err_t e = spi_device_polling_transmit(s_spi, &t);
            if (e != ESP_OK) { ESP_LOGW(TAG, "spi tx %u failed: %s", (unsigned)k, esp_err_to_name(e)); return; }
            p += k; len -= k; n -= k;
        }
    }
}

/* pixel rows: one DMA transaction per chunk (s_chunk is internal DMA RAM),
 * blocking polling transmit so CS/DC stay stable across the whole frame */
static void spi_tx_bulk(const void *data, size_t len)
{
    if (!s_spi || !len) return;
    spi_transaction_t t = { 0 };
    t.length = len * 8;
    t.tx_buffer = data;
    esp_err_t e = spi_device_polling_transmit(s_spi, &t);
    if (e != ESP_OK) ESP_LOGW(TAG, "spi bulk %u failed: %s", (unsigned)len, esp_err_to_name(e));
}

static void lcd_cmd(uint8_t cmd, const uint8_t *data, size_t len)
{
    cs_low();
    dc_cmd();
    spi_tx(&cmd, 1);
    if (data && len) {
        dc_data();
        spi_tx(data, len);
    }
    cs_high();
}

/* ST7735S 128x160 init (LCDWiki MSP1803/MSP1804 1.8" module sequence).
 * boot=true waits the datasheet wake/start-up times; boot=false is the fast
 * keepalive sent between frames (no GRAM clear, display stays on) to recover
 * from a display-off / sleep-in / stray-reset caused by SPI noise. */
static void st7735_init_sequence(bool boot)
{
    static const uint8_t b1[] = { 0x05, 0x3C, 0x3C };
    static const uint8_t b2[] = { 0x05, 0x3C, 0x3C };
    static const uint8_t b3[] = { 0x05, 0x3C, 0x3C, 0x05, 0x3C, 0x3C };
    static const uint8_t b4[] = { 0x03 };
    static const uint8_t c0[] = { 0x28, 0x08, 0x04 };
    static const uint8_t c1[] = { 0xC0 };
    static const uint8_t c2[] = { 0x0D, 0x00 };
    static const uint8_t c3[] = { 0x8D, 0x2A };
    static const uint8_t c4[] = { 0x8D, 0xEE };
    static const uint8_t c5[] = { 0x1A };
    static const uint8_t c6[] = { 0x05 };
    static const uint8_t madctl[] = { 0xA0 };      /* landscape: MY|MV, RGB order */
    static const uint8_t e0[] = { 0x03, 0x22, 0x07, 0x0A, 0x2E, 0x30, 0x25, 0x2A,
                                  0x28, 0x26, 0x2E, 0x3A, 0x00, 0x01, 0x03, 0x13 };
    static const uint8_t e1[] = { 0x04, 0x16, 0x06, 0x0D, 0x2D, 0x26, 0x23, 0x27,
                                  0x27, 0x25, 0x2D, 0x3B, 0x00, 0x01, 0x04, 0x13 };
    static const uint8_t colmod[] = { 0x05 };      /* 16-bit RGB565 */

    lcd_cmd(0x11, NULL, 0);                         /* Sleep Out */
    vTaskDelay(pdMS_TO_TICKS(boot ? 120 : 2));
    lcd_cmd(0xB1, b1, sizeof b1);                  /* frame rate control */
    lcd_cmd(0xB2, b2, sizeof b2);
    lcd_cmd(0xB3, b3, sizeof b3);
    lcd_cmd(0xB4, b4, sizeof b4);                  /* inversion control */
    lcd_cmd(0xC0, c0, sizeof c0);                  /* power control */
    lcd_cmd(0xC1, c1, sizeof c1);
    lcd_cmd(0xC2, c2, sizeof c2);
    lcd_cmd(0xC3, c3, sizeof c3);
    lcd_cmd(0xC4, c4, sizeof c4);
    lcd_cmd(0xC5, c5, sizeof c5);                  /* VCOM */
    lcd_cmd(0x17, c6, sizeof c6);                  /* ? LCDWiki MSP1803 step */
    lcd_cmd(0x36, madctl, sizeof madctl);          /* landscape */
    lcd_cmd(0xE0, e0, sizeof e0);                  /* +gamma */
    lcd_cmd(0xE1, e1, sizeof e1);                  /* -gamma */
    lcd_cmd(0x3A, colmod, sizeof colmod);          /* 16-bit/pixel */
    lcd_cmd(0x13, NULL, 0);                        /* Normal Display On */
    if (boot) vTaskDelay(pdMS_TO_TICKS(10));
    lcd_cmd(0x29, NULL, 0);                        /* Display On */
    if (boot) vTaskDelay(pdMS_TO_TICKS(120));
}

bool display_port_init(void)
{
    if (s_up) return true;
    build_filter_tables();
    backlight_init();
    backlight_set(0);

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << L18_PIN_LCD_CS) | (1ULL << L18_PIN_LCD_DC) | (1ULL << L18_PIN_LCD_RST),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&io) != ESP_OK) { ESP_LOGE(TAG, "gpio config failed"); return false; }
    cs_high();
    dc_data();

    s_chunk = heap_caps_aligned_alloc(64, CHUNK_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!s_chunk) { ESP_LOGE(TAG, "no memory for output chunk"); return false; }
    memset(s_chunk, 0, CHUNK_BYTES);

    spi_bus_config_t buscfg = {
        .mosi_io_num = L18_PIN_LCD_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = L18_PIN_LCD_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = CHUNK_BYTES,
    };
    esp_err_t e = spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (e != ESP_OK) { ESP_LOGE(TAG, "spi bus init failed: %s", esp_err_to_name(e)); return false; }
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = SPI_PCLK_HZ,
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 1,
    };
    e = spi_bus_add_device(LCD_HOST, &devcfg, &s_spi);
    if (e != ESP_OK) { ESP_LOGE(TAG, "spi device init failed: %s", esp_err_to_name(e)); return false; }

    /* hardware reset */
    gpio_set_level(L18_PIN_LCD_RST, 1); vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(L18_PIN_LCD_RST, 0); vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(L18_PIN_LCD_RST, 1); vTaskDelay(pdMS_TO_TICKS(120));

    st7735_init_sequence(true);
    s_last_keepalive_us = esp_timer_get_time();

    s_up = true;
    ESP_LOGI(TAG, "1.8in ST7735S 128x160 up (landscape 160x128, RGB565, raw SPI %dMHz, MOSI %d SCLK %d CS %d DC %d RST %d BL %d)",
             (int)(SPI_PCLK_HZ / 1000000), L18_PIN_LCD_MOSI, L18_PIN_LCD_SCLK, L18_PIN_LCD_CS,
             L18_PIN_LCD_DC, L18_PIN_LCD_RST, L18_PIN_LCD_BL);
    ESP_LOGI(TAG, "presenting the %dx%d tank scaled to %dx%d centred on %dx%d",
             (int)TANK_W, (int)TANK_H, IMG_W, LCD_H, LCD_W, LCD_H);
    return true;
}

static inline void put_pixel(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);                      /* ST7735S RGB565: MSB first (big-endian) */
    p[1] = (uint8_t)(v & 0xFF);
}

static void fill_solid(uint16_t color)
{
    for (int i = 0; i < LCD_W * CHUNK_ROWS; i++) put_pixel(s_chunk + (size_t)i * LCD_PIX_BYTES, color);
}

/* rows [y0, y1) of the 160x128 output: the 448x368 tank scaled to 156x128
 * centred (2 px black bars at the sides), centred bilinear 2x2 */
static void fill_chunk(const uint16_t *fb, int y0, int y1)
{
    for (int y = y0; y < y1; y++) {
        uint8_t *row = s_chunk + (size_t)(y - y0) * LCD_W * LCD_PIX_BYTES;
        int dy = s_inverted ? (LCD_H - 1 - y) : y;
        const bilin_t *by = &s_by[dy];
        const uint16_t *r0 = fb + (size_t)by->i0 * (int)TANK_W;
        const uint16_t *r1 = fb + (size_t)by->i1 * (int)TANK_W;
        const int fy = by->f, gy = 256 - fy;
        for (int x = 0; x < LCD_W; x++) {
            if (x < IMG_X0 || x >= IMG_X0 + IMG_W) {
                row[x * 2] = 0; row[x * 2 + 1] = 0;
                continue;
            }
            int ix = x - IMG_X0;
            int dx = s_inverted ? (IMG_W - 1 - ix) : ix;
            const bilin_t *bx = &s_bx[dx];
            const int fx = bx->f, gx = 256 - fx;
            /* PT_FB_SWAP=1: the frame holds each pixel byte-swapped (wire order) */
            const uint16_t p00 = FB_SWAP16(r0[bx->i0]), p10 = FB_SWAP16(r0[bx->i1]);
            const uint16_t p01 = FB_SWAP16(r1[bx->i0]), p11 = FB_SWAP16(r1[bx->i1]);
            const int32_t w00 = gx * gy, w10 = fx * gy, w01 = gx * fy, w11 = fx * fy;
            int32_t ar = (int32_t)((p00 >> 11) & 31) * w00 + (int32_t)((p10 >> 11) & 31) * w10
                       + (int32_t)((p01 >> 11) & 31) * w01 + (int32_t)((p11 >> 11) & 31) * w11;
            int32_t ag = (int32_t)((p00 >> 5) & 63) * w00 + (int32_t)((p10 >> 5) & 63) * w10
                       + (int32_t)((p01 >> 5) & 63) * w01 + (int32_t)((p11 >> 5) & 63) * w11;
            int32_t ab = (int32_t)(p00 & 31) * w00 + (int32_t)(p10 & 31) * w10
                       + (int32_t)(p01 & 31) * w01 + (int32_t)(p11 & 31) * w11;
            int r = (int)((ar + (1 << 15)) >> 16); if (r > 31) r = 31;
            int g = (int)((ag + (1 << 15)) >> 16); if (g > 63) g = 63;
            int b = (int)((ab + (1 << 15)) >> 16); if (b > 31) b = 31;
            uint16_t v = (uint16_t)((r << 11) | (g << 5) | b);
            put_pixel(row + (size_t)x * LCD_PIX_BYTES, v);   /* ST7735S RGB565 MSB first */
        }
    }
}

void display_port_flush(const uint16_t *fb)
{
    if (!s_up || !fb || !s_chunk) return;
    int64_t now_us = esp_timer_get_time();
    /* The ST7735S has no status readback on this 8-pin module (no MISO). A
     * stray command on noisy dupont wires can silently put it into Sleep In /
     * Display Off / software reset, leaving the backlight lit on a white
     * panel while the firmware keeps rendering. Re-send the configuration
     * registers between frames once a second; this does not touch GRAM, so
     * it is invisible on a healthy panel and restores it within ~1-2 s. */
    if (now_us - s_last_keepalive_us >= 1000000LL) {
        s_last_keepalive_us = now_us;
        st7735_init_sequence(false);
    }
    int64_t t0 = esp_timer_get_time();
    static const uint8_t caset[] = { 0x00, 0x00, 0x00, (uint8_t)(LCD_W - 1) };
    static const uint8_t raset[] = { 0x00, 0x00, 0x00, (uint8_t)(LCD_H - 1) };
    cs_low();
    dc_cmd(); uint8_t c = 0x2A; spi_tx(&c, 1);
    dc_data(); spi_tx(caset, sizeof caset);
    dc_cmd(); c = 0x2B; spi_tx(&c, 1);
    dc_data(); spi_tx(raset, sizeof raset);
    dc_cmd(); c = 0x2C; spi_tx(&c, 1);
    dc_data();
    int solid = s_test_mode == 1;
    if (solid) {
        static const uint16_t cols[5] = { 0xF800, 0x07E0, 0x001F, 0xFFFF, 0x0000 };
        fill_solid(cols[(s_frame_no / 15) % 5]);
    }
    for (int y = 0; y < LCD_H; y += CHUNK_ROWS) {
        int y1 = y + CHUNK_ROWS; if (y1 > LCD_H) y1 = LCD_H;
        if (!solid) fill_chunk(fb, y, y1);
        spi_tx_bulk(s_chunk, (size_t)(y1 - y) * LCD_W * LCD_PIX_BYTES);
    }
    cs_high();
    s_frame_no++;
    int64_t t1 = esp_timer_get_time();
    int64_t dt = t1 - t0;
    s_prof_acc_us += dt;
    s_flush_sum_us += dt;
    s_frames++;
    if (!s_last_report) s_last_report = t1;
    if (t1 - s_last_report > 5LL * 1000000) {
        float sec = (t1 - s_last_report) / 1e6f;
        ESP_LOGI(TAG, "display %.1f fps | flush %.1f ms", s_frames / sec, s_flush_sum_us / 1e3f / s_frames);
        s_frames = 0; s_flush_sum_us = 0; s_last_report = t1;
    }
}

void display_port_flush_prof(int64_t *wait_us, int64_t *send_us)
{
    if (wait_us) *wait_us = 0;
    if (send_us) *send_us = s_prof_acc_us;
    s_prof_acc_us = 0;
}
bool display_port_flush_async(const uint16_t *fb, void (*done)(const uint16_t *, void *), void *arg)
{
    (void)fb; (void)done; (void)arg; return false;
}
void display_port_flush_wait(const uint16_t *fb) { (void)fb; }
void display_port_flush_async_prof(int64_t *task_us, int *frames, int64_t *copy_us)
{
    if (task_us) *task_us = 0;
    if (frames) *frames = 0;
    if (copy_us) *copy_us = 0;
}

void display_port_sleep(void)
{
    backlight_set(0);
    if (s_spi) lcd_cmd(0x10, NULL, 0);             /* Sleep In */
    s_up = false;
}
void display_port_wake(void) { (void)display_port_init(); }
void display_port_set_inverted(bool inverted) { s_inverted = inverted; }
void display_port_set_quarter(int q) { (void)q; }
bool display_port_quarters(void) { return false; }
void display_port_set_view(int view) { (void)view; }
int display_port_view(void) { return DISPLAY_VIEW_FIT; }
void display_port_set_madctl(uint8_t v) { (void)v; }
uint8_t display_port_madctl(void) { return 0; }
void display_port_side_tune(int madctl, int gx, int gy) { (void)madctl; (void)gx; (void)gy; }
void display_port_side_info(int *madctl, int *gx, int *gy, bool *on) { *madctl = 0; *gx = *gy = 0; *on = false; }
void display_port_probe(bool on) { (void)on; }
void display_port_frame_origin(int *px, int *py) { *px = 0; *py = 0; }
void display_port_panel_to_tank(int px, int py, float *tx, float *ty) { *tx = (float)px; *ty = (float)py; }
void display_port_deep_sleep_pins(bool tp_awake_high) { (void)tp_awake_high; }
void display_port_deep_sleep_bus(void) {}
void display_port_deep_standby(void) {}
bool display_port_panel_power_check(void) { return false; }
uint32_t display_port_panel_heals(void) { return 0; }
int  display_port_boot_reg90(void) { return -1; }
bool display_port_panel_up(void) { return s_up; }
bool display_port_board_back(void) { return false; }
void display_port_panel_rail_test_off(void) {}

bool board_is_round(void) { return false; }
bool board_is_175(void) { return false; }
bool board_is_watch(void) { return false; }
bool board_is_square(void) { return false; }
bool board_has_expander(void) { return false; }
uint8_t board_es7210_addr(void) { return 0; }
const char *board_port_hw(void) { return NULL; }
bool board_port_probed(void) { return true; }
int  board_pwr_sense_pin(void) { return -1; }
void board_sd_select(bool on) { (void)on; }

i2c_master_bus_handle_t board_i2c_bus(void) { return NULL; }
