// app.h - glue owned by the main sketch file.
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "hw.h"

void app_loop_checkin(void);                 // long jobs in the loop task call this (upload handler)
void app_restart(const char* why_msg);       // posts the message, stops the heartbeat (rule 6), restarts
void app_factory_reset(void);                // erases the settings, then restarts
const char* app_reset_reason(void);          // plain words (RST_*)
uint32_t app_uptime_s(void);
void app_image_text(char* out, size_t outsz);   // which software slot runs + the first 8 digits of the image's own checksum
// the update upload tells the app so that the light and the gates follow
void app_update_running(bool on);
