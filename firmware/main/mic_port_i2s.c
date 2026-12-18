/* mic_port_i2s.c - I2S RX microphone knock detector for the custom 1.8in build.
 *
 * INMP441-style module: SCK -> GPIO4 (BCLK), WS -> GPIO5 (LRCLK), SD -> GPIO6
 * (mic data into ESP32 I2S DIN), VDD 3V3, GND common, L/R GND (left). The
 * detector reads 16 kHz, 32-bit stereo frames, high-passes both slots against
 * a slow DC/low-frequency tracker, and fires once on a loud rising edge with
 * a cooldown. A dedicated task on core 0 blocks on the I2S DMA read, so the
 * tank task never waits for the microphone. */
#include "mic_port.h"
#include "board_pins.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s_std.h"
#include <stdlib.h>
#include <string.h>

#define MIC_SAMPLE_RATE   16000
#define MIC_FRAMES        256                  /* 16 ms per block */
#define MIC_COOLDOWN_US   700000LL
#define MIC_START_BLOCKS  8                    /* ~128 ms settle before detecting */
#define MIC_MIN_THR       450000       /* measured: quiet room 40k..370k peaks, knocks 700k..3.1M */
#define MIC_LOG_US        3000000LL

static const char *TAG = "mic";
static i2s_chan_handle_t s_rx;
static bool s_ok;
static volatile int s_knocks;
static volatile int32_t s_peak, s_floor, s_thr, s_fixed_thr;
static volatile int s_blocks;
static int32_t s_lp, s_lp_r;
static int32_t s_peak_l, s_peak_r;
static int32_t s_win_l, s_win_r;
static bool s_prev_loud;
static int64_t s_last_knock_us, s_last_log_us;

void mic_port_simulate_knock(void) { __atomic_add_fetch(&s_knocks, 1, __ATOMIC_RELEASE); }

bool mic_port_take_knock(void)
{
    int n = __atomic_exchange_n(&s_knocks, 0, __ATOMIC_ACQ_REL);
    return n > 0;
}

void mic_port_set_threshold(int32_t v) { s_fixed_thr = v > 0 ? v : 0; }

void mic_port_get(int32_t *peak, int32_t *floor_v, int32_t *thr, int *knocks, bool *ok)
{
    if (peak) *peak = s_peak;
    if (floor_v) *floor_v = s_floor;
    if (thr) *thr = s_thr;
    if (knocks) *knocks = s_knocks;
    if (ok) *ok = s_ok;
}

static void mic_task(void *arg)
{
    (void)arg;
    static int32_t buf[MIC_FRAMES * 2];
    const int64_t start_us = esp_timer_get_time();
    s_last_log_us = start_us;
    for (;;) {
        size_t n = 0;
        esp_err_t e = i2s_channel_read(s_rx, buf, sizeof buf, &n, portMAX_DELAY);
        if (e != ESP_OK || n < sizeof(int32_t) * 2) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
        int frames = (int)(n / (sizeof(int32_t) * 2));
        int32_t peak = 0, pk_l = 0, pk_r = 0;
        for (int i = 0; i < frames; i++) {
            int32_t xl = buf[i * 2] >> 8;               /* left slot */
            int32_t xr = buf[i * 2 + 1] >> 8;           /* right slot */
            s_lp   += (xl - s_lp)   >> 5;
            s_lp_r += (xr - s_lp_r) >> 5;
            int32_t hl = xl - s_lp;   if (hl < 0) hl = -hl;
            int32_t hr = xr - s_lp_r; if (hr < 0) hr = -hr;
            if (hl > pk_l) pk_l = hl;
            if (hr > pk_r) pk_r = hr;
            /* INMP441 with L/R -> GND drives the LEFT slot; detection uses it */
            if (hl > peak) peak = hl;
        }
        s_peak_l = pk_l; s_peak_r = pk_r;
        if (pk_l > s_win_l) s_win_l = pk_l;
        if (pk_r > s_win_r) s_win_r = pk_r;
        s_blocks++;
        if (s_blocks == 1) s_floor = peak;
        int32_t floor_v = s_floor;
        int32_t thr = s_fixed_thr ? s_fixed_thr : (floor_v * 8 + 100000);
        if (thr < MIC_MIN_THR) thr = MIC_MIN_THR;
        if (s_blocks > MIC_START_BLOCKS) {
            /* adaptive floor: fast down on quiet, very slow up below the knock band */
            if (peak < floor_v) floor_v -= (floor_v - peak) / 8;
            else if (peak < thr) floor_v += (peak - floor_v) / 128;
            if (floor_v < 1) floor_v = 1;
            s_floor = floor_v;
            bool loud = peak > thr;
            int64_t now = esp_timer_get_time();
            if (loud && !s_prev_loud && now - s_last_knock_us > MIC_COOLDOWN_US) {
                s_last_knock_us = now;
                __atomic_add_fetch(&s_knocks, 1, __ATOMIC_RELEASE);
                ESP_LOGI(TAG, "knock! peak=%ld floor=%ld thr=%ld -> feed", (long)peak, (long)floor_v, (long)thr);
            }
            s_prev_loud = loud;
        }
        s_peak = peak; s_thr = thr;
        int64_t now = esp_timer_get_time();
        if (now - s_last_log_us > MIC_LOG_US) {
            s_last_log_us = now;
            ESP_LOGI(TAG, "level 3s max L=%ld R=%ld floor=%ld thr=%ld knocks=%d", (long)s_win_l, (long)s_win_r, (long)floor_v, (long)thr, s_knocks);
            s_win_l = s_win_r = 0;
        }
    }
}

void mic_port_init(void)
{
    if (s_ok) return;
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 4;
    chan_cfg.dma_frame_num = MIC_FRAMES;
    chan_cfg.auto_clear = true;
    esp_err_t e = i2s_new_channel(&chan_cfg, NULL, &s_rx);
    if (e != ESP_OK) { ESP_LOGW(TAG, "i2s_new_channel failed: %s", esp_err_to_name(e)); return; }
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(MIC_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = (gpio_num_t)L18_PIN_MIC_SCK,
            .ws = (gpio_num_t)L18_PIN_MIC_WS,
            .dout = I2S_GPIO_UNUSED,
            .din = (gpio_num_t)L18_PIN_MIC_SD,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
        },
    };
    e = i2s_channel_init_std_mode(s_rx, &std_cfg);
    if (e != ESP_OK) { ESP_LOGW(TAG, "i2s_channel_init_std_mode failed: %s", esp_err_to_name(e)); return; }
    e = i2s_channel_enable(s_rx);
    if (e != ESP_OK) { ESP_LOGW(TAG, "i2s_channel_enable failed: %s", esp_err_to_name(e)); return; }
    if (xTaskCreatePinnedToCore(mic_task, "mic", 4096, NULL, 5, NULL, 0) != pdPASS) {
        ESP_LOGW(TAG, "no task for mic"); return;
    }
    s_ok = true;
    ESP_LOGI(TAG, "I2S mic up: SCK %d WS %d SD %d, %d Hz, 32-bit stereo, knock -> feed", L18_PIN_MIC_SCK, L18_PIN_MIC_WS, L18_PIN_MIC_SD, MIC_SAMPLE_RATE);
}
