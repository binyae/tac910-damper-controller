// tac910_damper.ino - start-up order, the control task, the status light and the BOOT button.
#include <Arduino.h>
#include <esp_system.h>
#include <esp_ota_ops.h>
#include <esp_task_wdt.h>
#include <esp_app_desc.h>
#include "names.h"
#include "pins.h"
#include "hw.h"
#include "bus.h"
#include "chan.h"
#include "settings.h"
#include "net.h"
#include "web.h"
#include "console.h"
#include "app.h"

static volatile uint32_t s_loop_checkin_ms;
static volatile bool s_update_running;
static TaskHandle_t s_ctl_task;

void app_loop_checkin(void) { s_loop_checkin_ms = millis(); }
uint32_t app_uptime_s(void) { return (uint32_t)(hw_now_us() / 1000000LL); }
void app_update_running(bool on) { s_update_running = on; }

void app_image_text(char* out, size_t outsz) {
  char id[9] = "";
  esp_app_get_elf_sha256(id, sizeof(id));     // the first 8 hex digits of this image's own checksum
  const esp_partition_t* p = esp_ota_get_running_partition();
  snprintf(out, outsz, "slot %s, image id %s", p ? p->label : "?", id);
}

const char* app_reset_reason(void) {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return RST_POWER_ON;
    case ESP_RST_SW:       return RST_SOFTWARE;
    case ESP_RST_PANIC:    return RST_CRASH;
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return RST_WATCHDOG;
    case ESP_RST_BROWNOUT: return RST_BROWNOUT;
    default:               return RST_OTHER;
  }
}

// Let waiting messages leave (MQTT, serial) before a restart.
static void pump(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { app_loop_checkin(); net_loop(); delay(5); }
}

void app_restart(const char* why_msg) {
  if (why_msg && *why_msg) bus_msg("%s", why_msg);
  pump(500);
  hw_stop_for_restart();          // rule 6: the heartbeat stops before every software restart
  Serial.flush();
  esp_restart();
}

void app_factory_reset(void) {
  bus_msg("%s", MSG_FACTORY_RESET);
  pump(500);                                  // the message leaves first: nothing of the loop may run after the erase
  if (!settings_factory_erase()) {            // nothing was erased: say so and keep running
    bus_msg("%s", MSG_FACTORY_FAILED);
    return;
  }
  hw_stop_for_restart();
  Serial.flush();
  esp_restart();
}

// New software loaded over Wi-Fi is not trusted before it has run for a minute: the core would mark it
// "good" before setup(), this keeps that for later. If it cannot start properly, the next reset brings the
// previous software back.
extern "C" bool verifyRollbackLater(void) { return true; }

static void confirm_tick(void) {
  static bool done = false;
  static uint32_t next_ms = 60000;
  if (done || millis() < next_ms) return;
  const esp_partition_t* run = esp_ota_get_running_partition();
  esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
  if (!run || esp_ota_get_state_partition(run, &st) != ESP_OK || st != ESP_OTA_IMG_PENDING_VERIFY) { done = true; return; }
  if (hw_faults() & HWF_INIT) { done = true; return; }   // not healthy: never confirmed, so any restart brings the previous software back
  if (!hw_flash_gate(true)) { next_ms = millis() + 5000; return; }   // the mark is a flash write (rule 5)
  const esp_err_t e = esp_ota_mark_app_valid_cancel_rollback();
  hw_flash_gate(false);
  if (e == ESP_OK) { done = true; bus_msg("%s", MSG_UPDATE_CONFIRMED); }
  else next_ms = millis() + 5000;
}

// The control task: everything that decides about driving a wire. 1 ms rhythm, CPU 1.
static void ctl_task(void*) {
  esp_task_wdt_add(NULL);         // a control task that hangs for 5 s restarts the board (the heartbeat stops after 0.1 s)
  for (;;) {
    esp_task_wdt_reset();
    hw_ctl_checkin();             // rule 4: the heartbeat pauses if this stops coming
    chan_tick();
    if (millis() - s_loop_checkin_ms > 120000UL) {   // the loop task hangs: restart cleanly
      hw_stop_for_restart();
      esp_restart();
    }
    vTaskDelay(1);
  }
}

// ---- status light ----
// steady on: all good | slow blink: setup hotspot | quick blink: no Wi-Fi | on with a short gap: no home link
// very fast: a fault (sending is off) or an update in progress
static void led_tick(void) {
  uint32_t ms = millis();
  bool on;
  if (hw_faults() || s_update_running) on = (ms / 80) & 1;
  else if (net_setup_mode())           on = (ms / 500) & 1;
  else if (!net_wifi_up())             on = (ms / 200) & 1;
  else if (!net_mqtt_up())             on = (ms % 2000) > 150;
  else                                 on = true;
  hw_led(on);
}

// ---- BOOT button: hold 5 to 10 s, then let go = factory reset. A line that is simply stuck low never does it. ----
static void button_tick(void) {
  static uint32_t down_ms = 0;
  static bool was_down = false;
  bool down = hw_boot_button();
  uint32_t ms = millis();
  if (down && !was_down) down_ms = ms;
  if (down && ms - down_ms >= 5000 && ms - down_ms < 10000) hw_led((ms / 60) & 1);   // "let go now"
  if (!down && was_down) {
    uint32_t held = ms - down_ms;
    if (held >= 5000 && held < 10000) app_factory_reset();
  }
  was_down = down;
}

void setup() {
  hw_init_early();                // rule 6: all drive pins taken back and low before anything else
  Serial.begin(115200);
  delay(30);
  Serial.printf("\n%s %s (%s)\n", FW_PRODUCT, FW_VERSION, FW_BUILD_DATE);
  bus_begin();
  settings_load();

  int guard_bad = -1;
  const bool guard_ok = hw_guard_off_check(&guard_bad);   // every jack: no drive without the heartbeat
  hw_start();

  ChanCfg cfg;
  memset(&cfg, 0, sizeof(cfg));
  for (int i = 0; i < NUM_JACKS; i++) cfg.source[i] = g_set.source[i];
  cfg.valid_min = g_set.valid_min;
  chan_init(&cfg);

  s_loop_checkin_ms = millis();
  xTaskCreatePinnedToCore(ctl_task, "ctl", 8192, NULL, 18, &s_ctl_task, 1);

  bus_msg(MSG_STARTED, FW_VERSION, FW_BUILD_DATE, app_reset_reason());
  if (!guard_ok) bus_msg(MSG_GUARD_FAIL, JACK_NAME[(guard_bad >= 0 && guard_bad < NUM_JACKS) ? guard_bad : 0]);

  net_begin();
  web_begin();
  console_begin();
}

void loop() {
  app_loop_checkin();
  net_loop();
  web_loop();
  console_loop();
  led_tick();
  button_tick();
  confirm_tick();
  delay(2);
}
