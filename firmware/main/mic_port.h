/* mic_port.h - I2S MEMS microphone (INMP441-style) knock detector for the
 * custom 1.8in ST7735S build. Pins: SCK GPIO4, WS GPIO5, SD GPIO6; VDD 3V3,
 * GND, L/R GND (left channel; both slots are scanned). */
#ifndef MIC_PORT_H
#define MIC_PORT_H
#include <stdbool.h>
#include <stdint.h>

void mic_port_init(void);
bool mic_port_take_knock(void);          /* one detected knock consumed; false = none */
void mic_port_simulate_knock(void);      /* director `mic knock`: test feed path */
void mic_port_set_threshold(int32_t v);  /* 0 = adaptive; >0 = fixed high-pass peak */
void mic_port_get(int32_t *peak, int32_t *floor_v, int32_t *thr, int *knocks, bool *ok);

#endif
