// USB host diagnostics: a log of what happens on the USB-A ports (devices arriving and
// leaving, with their IDs and type), shown on the web page and in the serial log.
#pragma once

#include <stddef.h>
#include "esp_err.h"

// Call after usb_host_install(). Registers a USB host client that only watches.
esp_err_t usb_diag_start(void);
// Logs every enumerated device, hubs included (hubs get no client event of their own).
void usb_diag_describe_all(void);
// Adds a line to the event log (also logged to the serial port).
void usb_diag_note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
// Writes the event log as a JSON array of strings, oldest first. Returns the length.
size_t usb_diag_events_json(char *out, size_t len);
