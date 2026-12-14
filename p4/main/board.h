/* Waveshare ESP32-P4-Pico, left header. Silk prints these GPIO numbers. */
#pragma once

#define PIN_BUS_CLK     15              /* C5 PARLIO TX clock out (XIAO MTMS pad, a C5 strapping pin: never pulled) */
#define PIN_BUS_D0      2               /* C5 D4, DAC LSB */
#define PIN_BUS_D1      3               /* C5 D5 */
#define PIN_BUS_D2      4               /* C5 D6 */
#define PIN_BUS_D3      5               /* C5 D7 */
#define PIN_BUS_D4      6               /* C5 D8 */
#define PIN_BUS_D5      14              /* C5 D9, DAC MSB */

#define PIN_C5_RST      16              /* to the XIAO C5 RST back pad; open drain, low = C5 held in reset */

/* Raw I/Q from the C5's modem debug pads (C5VRX drives them at all times):
 * bits 0..3 Q, 4..7 I, each sign plus 3 bits. C5 pad in the comment. */
#define PIN_IQ_0        17              /* C5 D0 */
#define PIN_IQ_1        18              /* C5 D1 */
#define PIN_IQ_2        19              /* C5 D2 */
#define PIN_IQ_3        21              /* C5 D3, Q sign */
#define PIN_IQ_4        22              /* C5 D10 */
#define PIN_IQ_5        23              /* C5 MTDO */
#define PIN_IQ_6        26              /* C5 MTDI */
#define PIN_IQ_7        27              /* C5 MTCK, I sign */

#define PIN_C5_CMD_TX   32              /* to the C5 BOOT pad: UART TX, open drain on the C5's BOOT pull-up; released with no host */
#define C5_CMD_BAUD     115200

#define BUS_CLK_HZ      40000000u       /* C5VRX transport.c output_clk_freq_hz */
