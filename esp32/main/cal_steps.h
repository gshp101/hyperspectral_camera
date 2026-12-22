// The calibration shots, run from the web page:
//
//   registration  slit and grating OUT. One HQ camera frame and one webcam frame of the same
//                 detailed scene. Gives the map from HQ camera pixels to webcam pixels, so a
//                 scan pulls the webcam pixels that see the slit. Also finds which way up the
//                 HQ camera is mounted (any quarter turn, mirrored or not) and sets it to turn
//                 its frames so that the slit runs down the columns, as every later step expects.
//   slit          (optional) slit IN, grating OUT, evenly lit. Finds where the slit falls on
//                 the HQ camera frame. Without it the frame centre is used.
//   smile         slit and grating IN, pointed at a broadband source (daylight is best).
//                 Measures the sideways shift of the spectrum on every row.
//   wavelength    slit and grating IN, a fluorescent lamp in the scene. A short scan (or, with
//                 a sweep of 0, frames held still on the lamp); the rows that see the lamp are
//                 smile-corrected and added, the lamp's mercury and phosphor lines found and
//                 matched to their wavelengths, and a wavelength fitted to each raw column.
//
// Each shot saves its raw frame on the card (CAL_REG.r12, CAL_SLIT.r12, CAL_SMILE.r12, CAL_WL.r12
// with a .json beside each, plus CAL_REG.jpg from the webcam and the lamp spectrum CAL_WL.csv)
// and writes the result into calibration.json. Shots run in their own task; poll
// calsteps_get_status().
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum { CALSTEP_REGISTRATION, CALSTEP_SLIT, CALSTEP_SMILE, CALSTEP_WAVELENGTH } calstep_t;
typedef enum { CALSTATE_IDLE, CALSTATE_CAPTURING, CALSTATE_COMPUTING, CALSTATE_DONE, CALSTATE_FAILED } calstate_t;

typedef struct {
    calstate_t state;
    calstep_t step;
    uint32_t exposure_us;     // exposure used (after auto exposure)
    uint32_t elapsed_ms;
    int frames, frames_expected;   // wavelength scan progress
    char message[480];        // result or error, in words
} calsteps_status_t;

// exposure_us = 0 picks the exposure automatically. angle_deg: the wavelength scan's sweep
// (0 = hold still), ignored by the other steps.
esp_err_t calsteps_start(calstep_t step, uint32_t exposure_us, float angle_deg);
// Stops a wavelength scan early (nothing is saved). The other steps are too short to stop.
void calsteps_cancel(void);
bool calsteps_busy(void);
void calsteps_get_status(calsteps_status_t *st);
const char *calsteps_step_name(calstep_t step);
const char *calsteps_state_name(calstate_t state);
