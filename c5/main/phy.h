/* C5VRX-5 by Twotoz and the C5VRX contributors: owned access to the pinned
 * ESP32-C5 PHY (from legacy/c5vrx4/main/phy_rx_lab.c). Writes outside the public
 * API run only on the libphy whose SHA256 the build verified
 * (C5VRX_PHY_PINNED); on any other PHY they refuse and return false. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* Recursive PHY transaction. Every end publishes a new generation, so a
 * control decision taken before a retune is never applied after it. */
void phy_begin(void);
void phy_end(void);
uint32_t phy_generation(void);
bool phy_busy(void);
/* Non-blocking gain/offset ownership without a new generation. */
bool phy_try_actuator(uint32_t expected_generation);
bool phy_try_actuator_wait(uint32_t expected_generation, uint32_t wait_ticks);   /* bounded wait for the lock */
void phy_end_actuator(void);
/* Receive observers invalidate buffered evidence BEFORE a physical change.
 * Hook must be nonblocking, allocation-free, and must not acquire PHY ownership.
 * Register once during observer setup; NULL removes it. */
void phy_set_observation_hook(void (*hook)(void));
void phy_observation_changed(void);

/* Analog RX filter, after ESPARGOS esp-sdr (GPL-3.0, commit ac627b0b):
 * BBTOP 0x67 regs 6/7 hold the RX0 capacitor code (absolute low six bits),
 * regs 8..13 the second stage (calibrated bytes + skirt offset). The
 * calibrated bytes are captured once after PHY init. */
#define PHY_FILTER_CALIBRATED (-1)
bool phy_filter_capture_base(void);
bool phy_filter_set_code(int code);
bool phy_filter_set_skirt(int offset);
int phy_filter_code(void);
int phy_filter_skirt(void);
int phy_filter_calibrated_code(void);
/* Hardware read-back of BBTOP 0x67 regs 6..13 against the bytes the shadow
 * code/skirt imply. The write-time read-back alone cannot see a later
 * vendor write (gain force, channel setup) restoring other bytes. Returns
 * the number of mismatching registers (0 = live filter as set), -1 when
 * unsupported; hw[8]/want[8] receive the bytes when not NULL. */
int phy_filter_hw_mismatch(uint8_t hw[8], uint8_t want[8]);

/* PR #244: fixed production digital RX filter, separate from the analog
 * capacitor/skirt setting. Only mode 0 is exposed; other modes remain lab
 * research. The vendor-selected ADC rate is preserved. Unsupported PHYs
 * refuse the write and report -1 for readback. */
#define PHY_DFILT_MODE_DEFAULT 0
bool phy_dfilt_apply_default(void);
int phy_dfilt_hw_mode(void);

/* RX DC DACs (PBUS blocks 2/3 bank 2). A hold forces one pair in PBUS
 * debug mode with every owned live word re-asserted; any gain write or PHY
 * restore releases it first (rf.c) and the post-gain hook re-holds. */
typedef struct {
    bool measured;
    int codes[2];
    int residual_mcells[2];
} phy_dco_result_t;
esp_err_t phy_dco_search(bool (*measure)(int dc[2]), phy_dco_result_t *res);
/* The same search started from given codes (a converged neighbour row) instead
 * of the live ones: start NULL = phy_dco_search. */
esp_err_t phy_dco_search_from(bool (*measure)(int dc[2]), const int start[2], phy_dco_result_t *res);
/* The same codes for a row whose receiver noise is below one quantizer step:
 * the IQ is one fixed code, so the DC is found per axis by bisection on the
 * code where that fixed code flips (DC within half a cell). measured=false
 * when an axis has no flip within the search range. */
esp_err_t phy_dco_search_flat(bool (*measure)(int dc[2]), phy_dco_result_t *res);
esp_err_t phy_dco_hold(int code_i, int code_q);
bool phy_dco_release(void);
bool phy_dco_held(void);
/* PBUS DC words, read back: bank 1 (written by the vendor PHY) and bank 2
 * (the pair the hold forces), I then Q. false without the pinned PHY. */
bool phy_dco_banks(int bank1[2], int bank2[2]);
#define PHY_DCO_TRY_MAX 8   /* codes per verified live trial (phy_dco_try_pair) */
bool phy_dco_nudge(int di, int dq, int out[2]);
/* Sample the actual current DAC pair twice; no mode change or assumed codes.
 * try_pair requires the caller's PHY actuator lease and an exact actual
 * RF/BB/fine match to packed_gain. A one-code trial may enter debug hold.
 * ESP_OK: target verified; ESP_ERR_INVALID_STATE: refused before writes;
 * ESP_FAIL: target failed, original pair verified; ESP_ERR_INVALID_RESPONSE:
 * even original restoration failed. Caller must invalidate sample epochs on
 * any attempted write and keep a last validated pair until remeasurement. */
bool phy_dco_read_pair(int out[2]);
esp_err_t phy_dco_try_pair(uint32_t packed_gain, const int expected[2], const int target[2]);
