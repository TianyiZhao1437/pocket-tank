/* display_port_st7789.c - the custom 1.54in build: an external 240x240 ST7789
 * LCD module on a plain ESP32-S3 dev board, 4-wire SPI, no touch.
 *
 * The tank still renders its 448x368 RGB565 frame (common/render.c). This
 * port presents it on the 240x240 glass: scaled to 240x197 with a 2x2 box
 * filter and centred (21 px black above, 22 px below). The 240x240 panel is
 * the ST7789VW the Waveshare 1.54inch LCD Module uses; its init sequence is
 * the one Waveshare's demo sends (gamma / power / VCOM), followed by the
 * IDF esp_lcd_panel_st7789 driver's basic init. Wiring is in board_pins.h
 * (L154_PIN_*):
 *   VCC 3V3, GND, DIN/MOSI 11, CLK/SCLK 12, CS 10, DC 9, RST 8, BL 7.
 *
 * No touch, no PMIC, no IMU, no codec, no RTC: the board_* answers below are
 * the plain-dev-board ones. The director console and USB serial stay on the
 * native USB port (USB Serial/JTAG), as on the other S3 builds. */
#include "display_port.h"
#include "board_pins.h"
#include "tank.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <string.h>

#define LCD_HOST          SPI2_HOST
#define LCD_W             240
#define LCD_H             240
#define IMG_H             197                       /* 448x368 fit to 240 wide: 197.14 -> 197 */
#define IMG_Y0            ((LCD_H - IMG_H) / 2)     /* 21 */
#define CHUNK_ROWS        32
#define CHUNK_PIXELS      (LCD_W * CHUNK_ROWS)
#define CHUNK_BYTES       (CHUNK_PIXELS * 2)
#define SPI_PCLK_HZ       (40 * 1000 * 1000)
#define BL_PWM_HZ         20000
#define BL_PWM_BITS       8
#define BL_PWM_MAX        ((1 << BL_PWM_BITS) - 1)

static const char *TAG = "display";
static esp_lcd_panel_handle_t s_panel;
static esp_lcd_panel_io_handle_t s_io;
static SemaphoreHandle_t s_done;
static uint16_t *s_chunk;
static bool s_up;
static bool s_inverted;
static uint8_t s_brightness = 0xFF;
static bool s_bl_inited;
static int64_t s_prof_send_us;
static int64_t s_prof_acc_us;
static uint32_t s_frames;
static int64_t s_last_report;
static int64_t s_flush_sum_us;

static bool color_done_cb(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    (void)io; (void)edata;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR((SemaphoreHandle_t)user_ctx, &woken);
    return woken == pdTRUE;
}

static void send_cmd(uint8_t cmd, const uint8_t *data, size_t len)
{
    if (!s_io) return;
    esp_err_t e = esp_lcd_panel_io_tx_param(s_io, cmd, data, len);
    if (e != ESP_OK) ESP_LOGW(TAG, "st7789 cmd 0x%02x failed: %s", cmd, esp_err_to_name(e));
}

/* Waveshare's 1.54inch LCD Module register set (LCD_1in54.c, LCD_1IN54_InitReg):
 * power / VCOM / gate / gamma for this glass. The IDF driver has already
 * sent SLPOUT, MADCTL, COLMOD and RAMCTRL; these follow it. */
static void st7789_waveshare_init(void)
{
    static const uint8_t b2[] = { 0x0C, 0x0C, 0x00, 0x33, 0x33 };
    static const uint8_t b7[] = { 0x35 };
    static const uint8_t bb[] = { 0x19 };
    static const uint8_t c0[] = { 0x2C };
    static const uint8_t c2[] = { 0x01 };
    static const uint8_t c3[] = { 0x12 };
    static const uint8_t c4[] = { 0x20 };
    static const uint8_t c6[] = { 0x0F };
    static const uint8_t d0[] = { 0xA4, 0xA1 };
    static const uint8_t e0[] = { 0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F, 0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23 };
    static const uint8_t e1[] = { 0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F, 0x44, 0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23 };
    send_cmd(0xB2, b2, sizeof b2);
    send_cmd(0xB7, b7, sizeof b7);
    send_cmd(0xBB, bb, sizeof bb);
    send_cmd(0xC0, c0, sizeof c0);
    send_cmd(0xC2, c2, sizeof c2);
    send_cmd(0xC3, c3, sizeof c3);
    send_cmd(0xC4, c4, sizeof c4);
    send_cmd(0xC6, c6, sizeof c6);
    send_cmd(0xD0, d0, sizeof d0);
    send_cmd(0xE0, e0, sizeof e0);
    send_cmd(0xE1, e1, sizeof e1);
}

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
        .gpio_num = L154_PIN_LCD_BL,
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

bool display_port_init(void)
{
    if (s_up) return true;
    backlight_init();
    backlight_set(0);                              /* dark until the first frame */

    spi_bus_config_t buscfg = {
        .mosi_io_num = L154_PIN_LCD_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = L154_PIN_LCD_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = CHUNK_BYTES,
    };
    esp_err_t e = spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (e != ESP_OK) { ESP_LOGE(TAG, "spi bus init failed: %s", esp_err_to_name(e)); return false; }

    s_done = xSemaphoreCreateBinary();
    s_chunk = heap_caps_malloc(CHUNK_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!s_done || !s_chunk) { ESP_LOGE(TAG, "no memory for display buffers"); return false; }

    esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = L154_PIN_LCD_CS,
        .dc_gpio_num = L154_PIN_LCD_DC,
        .spi_mode = 0,
        .pclk_hz = SPI_PCLK_HZ,
        .trans_queue_depth = 1,
        .on_color_trans_done = color_done_cb,
        .user_ctx = s_done,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    e = esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_cfg, &s_io);
    if (e != ESP_OK) { ESP_LOGE(TAG, "panel io init failed: %s", esp_err_to_name(e)); return false; }

    esp_lcd_panel_dev_config_t pcfg = {
        .reset_gpio_num = L154_PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .data_endian = LCD_RGB_DATA_ENDIAN_BIG,
        .bits_per_pixel = 16,
    };
    e = esp_lcd_new_panel_st7789(s_io, &pcfg, &s_panel);
    if (e != ESP_OK) { ESP_LOGE(TAG, "st7789 panel init failed: %s", esp_err_to_name(e)); return false; }

    esp_lcd_panel_reset(s_panel);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_lcd_panel_init(s_panel);
    st7789_waveshare_init();
    esp_lcd_panel_set_gap(s_panel, 0, 0);
    esp_lcd_panel_invert_color(s_panel, true);     /* the 1.54 IPS panel: 0x21 INVON */
    esp_lcd_panel_disp_on_off(s_panel, true);

    s_up = true;
    ESP_LOGI(TAG, "1.54in ST7789 240x240 up (SPI 40MHz, MOSI %d SCLK %d CS %d DC %d RST %d BL %d)",
             L154_PIN_LCD_MOSI, L154_PIN_LCD_SCLK, L154_PIN_LCD_CS, L154_PIN_LCD_DC, L154_PIN_LCD_RST, L154_PIN_LCD_BL);
    ESP_LOGI(TAG, "presenting the %dx%d tank scaled to %dx%d centred on %dx%d",
             (int)TANK_W, (int)TANK_H, LCD_W, IMG_H, LCD_W, LCD_H);
    return true;
}

static inline uint16_t avg4_rgb565(uint16_t a, uint16_t b, uint16_t c, uint16_t d)
{
    unsigned r = ((a >> 11) & 31) + ((b >> 11) & 31) + ((c >> 11) & 31) + ((d >> 11) & 31);
    unsigned g = ((a >> 5) & 63) + ((b >> 5) & 63) + ((c >> 5) & 63) + ((d >> 5) & 63);
    unsigned bl = (a & 31) + (b & 31) + (c & 31) + (d & 31);
    return (uint16_t)(((r >> 2) << 11) | ((g >> 2) << 5) | (bl >> 2));
}

/* Fill rows [y0, y1) of the 240x240 output with the scaled tank (or black
 * bars), big-endian RGB565 for the ST7789. s_inverted turns the picture 180
 * degrees (not wired to an IMU on this build; kept for the director/compat). */
static void fill_rows(const uint16_t *fb, int y0, int y1)
{
    uint8_t *out = (uint8_t *)s_chunk;
    for (int y = y0; y < y1; y++) {
        uint8_t *row = out + (size_t)(y - y0) * LCD_W * 2;
        int iy = y - IMG_Y0;
        if (iy < 0 || iy >= IMG_H) { memset(row, 0, LCD_W * 2); continue; }
        int dy = s_inverted ? (IMG_H - 1 - iy) : iy;
        int sy0 = (dy * (int)TANK_H) / IMG_H;
        int sy1 = sy0 + 1 < (int)TANK_H ? sy0 + 1 : sy0;
        const uint16_t *r0 = fb + (size_t)sy0 * (int)TANK_W;
        const uint16_t *r1 = fb + (size_t)sy1 * (int)TANK_W;
        for (int x = 0; x < LCD_W; x++) {
            int dx = s_inverted ? (LCD_W - 1 - x) : x;
            int sx0 = (dx * (int)TANK_W) / LCD_W;
            int sx1 = sx0 + 1 < (int)TANK_W ? sx0 + 1 : sx0;
            uint16_t v = avg4_rgb565(r0[sx0], r0[sx1], r1[sx0], r1[sx1]);
            row[x * 2] = (uint8_t)(v >> 8);
            row[x * 2 + 1] = (uint8_t)(v & 0xFF);
        }
    }
}

void display_port_flush(const uint16_t *fb)
{
    if (!s_panel || !fb) return;
    int64_t t0 = esp_timer_get_time();
    for (int y = 0; y < LCD_H; y += CHUNK_ROWS) {
        int y1 = y + CHUNK_ROWS; if (y1 > LCD_H) y1 = LCD_H;
        fill_rows(fb, y, y1);
        xSemaphoreTake(s_done, 0);                 /* drop a stale completion */
        esp_err_t e = esp_lcd_panel_draw_bitmap(s_panel, 0, y, LCD_W, y1, s_chunk);
        if (e != ESP_OK) ESP_LOGW(TAG, "draw %d..%d failed: %s", y, y1, esp_err_to_name(e));
        if (xSemaphoreTake(s_done, pdMS_TO_TICKS(200)) != pdTRUE) ESP_LOGW(TAG, "draw %d..%d timed out", y, y1);
    }
    int64_t t1 = esp_timer_get_time();
    s_prof_send_us = t1 - t0;
    s_prof_acc_us += s_prof_send_us;
    s_flush_sum_us += s_prof_send_us;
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
    if (s_panel) esp_lcd_panel_disp_on_off(s_panel, false);
}
void display_port_wake(void)
{
    if (!s_panel) return;
    esp_lcd_panel_reset(s_panel);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_lcd_panel_init(s_panel);
    st7789_waveshare_init();
    esp_lcd_panel_invert_color(s_panel, true);
    esp_lcd_panel_disp_on_off(s_panel, true);
    backlight_set(s_brightness);
}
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

/* No I2C devices on this build: a NULL bus makes the PMIC / RTC / IMU / codec
 * probes return false cleanly (the same path as a board with no chips). */
i2c_master_bus_handle_t board_i2c_bus(void) { return NULL; }
