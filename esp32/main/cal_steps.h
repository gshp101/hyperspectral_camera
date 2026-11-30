// The calibration shots, run from the web page:
//
//   registration  slit and grating OUT. One HQ camera frame and one webcam frame of the same
//                 detailed scene. Gives the map from HQ camera pixels to webcam pixels, so a
//                 scan pulls the webcam pixels that see the slit.
//   slit          (optional) slit IN, grating OUT, evenly lit. Finds where the slit falls on
//                 the HQ camera frame. Without it the frame centre is used.
//   smile         slit and grating IN, pointed at a broadband source (daylight is best).
//                 Measures the sideways shift of the spectrum on every row.
//
// Each shot saves its raw frame on the card (CAL_REG.r12, CAL_SLIT.r12, CAL_SMILE.r12 with a
// .json beside each, plus CAL_REG.jpg from the webcam) and writes the result into
// calibration.json. Shots run in their own task; poll calsteps_get_status().
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum { CALSTEP_REGISTRATION, CALSTEP_SLIT, CALSTEP_SMILE } calstep_t;
typedef enum { CALSTATE_IDLE, CALSTATE_CAPTURING, CALSTATE_COMPUTING, CALSTATE_DONE, CALSTATE_FAILED } calstate_t;

typedef struct {
    calstate_t state;
    calstep_t step;
    uint32_t exposure_us;     // exposure used (after auto exposure)
    uint32_t elapsed_ms;
    char message[320];        // result or error, in words
} calsteps_status_t;

// exposure_us = 0 picks the exposure automatically.
esp_err_t calsteps_start(calstep_t step, uint32_t exposure_us);
bool calsteps_busy(void);
void calsteps_get_status(calsteps_status_t *st);
const char *calsteps_step_name(calstep_t step);
const char *calsteps_state_name(calstate_t state);
