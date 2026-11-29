"""Exercise the real main sketch's six- and eight-channel RC/mode controls."""
import argparse
import os
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[2]
FIRMWARE = ROOT / "src/main"


def extract_function(source, name):
    match = re.search(r"^[^\n;{}]*\b" + re.escape(name) +
                      r"\([^;]*?^\{\n.*?^\}", source,
                      re.MULTILINE | re.DOTALL)
    if not match:
        raise ValueError(f"Missing firmware function: {name}")
    return match[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", required=True)
    args = parser.parse_args()
    build = ROOT / "build/main-radio-layout-tests"
    build.mkdir(parents=True, exist_ok=True)
    main_source = (FIRMWARE / "main.ino").read_text()
    constants = []
    for name in ("RC_VALID_MIN_US", "RC_VALID_MAX_US", "RC_FRAME_TIMEOUT_MS",
                 "stick_deadzone_percent", "throttle_low_percent", "wifi_entry_max_rpm",
                 "mode_switch_hold_ms", "config_stage_advance_window_ms",
                 "config_stage_advance_press_count", "config_clear_press_count",
                 "TANK_BOOST_SAMPLE_INTERVAL_MS", "TANK_DRIVE_LIMIT",
                 "TANK_STEERING_LIMIT", "TANK_BOOST_DRIVE_LIMIT",
                 "TANK_BOOST_STEERING_LIMIT", "MIN_MOTOR_FULL_SCALE_PERCENT",
                 "MAX_MOTOR_FULL_SCALE_PERCENT", "WIFI_AP_HEALTH_INTERVAL_MS",
                 "WIFI_AP_RETRY_INTERVAL_MS"):
        match = re.search(r"^(?:constexpr|const) [^\n;]*\b" + name +
                          r"\s*=[^;]+;", main_source, re.MULTILINE)
        if not match:
            raise ValueError(f"Missing firmware constant: {name}")
        constants.append(match[0])
    enums = []
    for name in ("RobotState", "ConfigCalibrationStage"):
        enums.append(re.search(r"enum " + name + r"(?:\s*:\s*\w+)?\s*\{[^}]*\};",
                               main_source)[0])
    bodies = []
    for filename, names in {
        "Heading.ino": ["stick_percent_centered", "clearCorrectionTable",
                        "sortCorrectionTable", "setCorrectionPoint"],
        "Motor_Control.ino": ["spin_requested_command", "reset_tank_boost",
                              "update_tank_boost", "tank_drive"],
        "main.ino": ["robot_state_name", "set_robot_state", "config_entry_controls_safe",
                     "enter_config_mode", "exit_config_mode", "update_config_mode",
                     "wifi_entry_requested", "handle_config_save_button",
                     "update_spin_direction_input"],
        "RC_Handler.ino": ["set_safe_channels", "rc_frame_values_valid", "update_channels"],
        "Wifi_Handler.ino": ["service_wifi_mode"],
    }.items():
        source = (FIRMWARE / filename).read_text()
        bodies.extend(extract_function(source, name) for name in names)
    source = r'''
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include "Radio_Layout.h"
#include "Spin_Calibration.h"
using String = std::string;
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
// Keep diagnostics enabled so their argument/index expressions are compiled.
void log_line(const char *) {}
void log_format(const char *, ...) {}
#define DEBUG_LOG(...) log_line(__VA_ARGS__)
#define DEBUG_LOGF(...) log_format(__VA_ARGS__)
'''
    source += "\n".join(constants + enums)
    source += r'''
int duty[NUM_CHANNELS + 1] = {};
int rpm = 0, motorL = 0, motorR = 0;
float spin_throttle_input_percent = 0, motor_full_scale_percent = 100;
bool reversed = false, rc_status = false, config_mode = false, wifi_mode_active = false;
bool motor_on = false, accel_sensor_healthy = true, battery_critical_latched = false;
bool pending_translation_enabled = false;
bool wifi_switch_release_required = false, config_save_latched = false;
bool tank_boost_active = false, tank_boost_sampled = false;
unsigned long tank_boost_last_sample_ms = 0;
unsigned long now_ms = 100, last_valid_rc_frame_ms = 0, rec_gap = 0;
unsigned long config_entry_high_start_ms = 0, wifi_entry_high_start_ms = 0;
unsigned long config_stage_press_start_ms = 0, last_config_adjust_ms = 0;
unsigned long wifi_rc_loss_since_ms = 0, wifi_ap_last_health_check_ms = 0;
unsigned long wifi_ap_last_restart_attempt_ms = 0;
int config_stage_press_count = 0, last_rec = 0;
unsigned int invalid_rc_frame_count = 0;
uint32_t total_invalid_rc_frame_count = 0;
float accel_zero_x_g_offset = 0, accel_zero_y_g_offset = 0, rpm_variation_ewma = 0;
SpinCalibration spin_calibration[2];
ConfigCalibrationStage config_calibration_stage = CONFIG_STAGE_RPM;
RobotState robot_state = ROBOT_ARMED_IDLE, last_operating_state = ROBOT_ARMED_IDLE;
bool stable_rpm = true, wifi_ap_services_ready = true, diagnostic_dns_active = true;
int config_saves = 0, zero_calls = 0, wifi_exits = 0;
String last_feedback;
unsigned long millis() { return now_ms; }
long map(long value, long in_low, long in_high, long out_low, long out_high) {
  return (value - in_low) * (out_high - out_low) / (in_high - in_low) + out_low;
}
struct FakeIBus {
  int cnt_rec = 0, reads = 0, greatest_read = -1;
  std::array<int, 14> frame = {};
  void loop() {}
  int readChannel(int index) {
    assert(index >= 0 && index < NUM_CHANNELS);
    ++reads;
    if(index > greatest_read) greatest_read = index;
    return frame.at(index);
  }
} IBus;
void reset_loop_task_watchdog() {}
void session_note_rc_status(bool) {}
void session_on_state_transition(int, int) {}
void update_motors() {}
void updateLED() {}
void save_config_settings() { ++config_saves; }
void set_accel_zero_offset() {
  assert(motorL == 0 && motorR == 0);
  ++zero_calls;
}
void show_led_feedback(String status, unsigned long, int = 0, int = -1) {
  last_feedback = status;
}
bool rpm_is_stable() { return stable_rpm; }
struct FakeOTA { void handle() {} } ArduinoOTA;
struct FakeDns {
  void processNextRequest() {}
  bool start(int, const char *, int) { return true; }
} diagnostic_dns_server;
struct FakeWiFi { int softAPIP() { return 0; } } WiFi;
const int DNS_DEFAULT_PORT = 53;
void session_web_service() {}
bool diagnostic_access_point_healthy() { return true; }
void restart_diagnostic_network_services() {}
bool start_diagnostic_network_services(bool) { return true; }
void exit_wifi_mode() { wifi_mode_active = false; ++wifi_exits; }
'''
    source += "\n".join(bodies)
    source += r'''
void reset_controls() {
  ++now_ms;
  rc_status = accel_sensor_healthy = true;
  config_mode = wifi_mode_active = battery_critical_latched = motor_on = false;
  reversed = wifi_switch_release_required = config_save_latched = false;
  config_entry_high_start_ms = wifi_entry_high_start_ms = 0;
  config_stage_press_start_ms = 0;
  config_stage_press_count = 0;
  config_calibration_stage = CONFIG_STAGE_RPM;
  motorL = motorR = rpm = 0;
  motor_full_scale_percent = 100;
  for(int channel = 1; channel <= NUM_CHANNELS; ++channel) duty[channel] = 50;
  duty[CH_SPIN_THROTTLE] = 0;
  spin_throttle_input_percent = 0;
  duty[CH_WIFI_MODE] = duty[CH_CONFIG_MODE] = duty[CH_CONFIG_SAVE] = 0;
  if(!SIX_CHANNEL_RADIO) duty[CH_SPIN_DIR] = 0;
  spin_calibration[0] = SpinCalibration{};
  spin_calibration[1] = SpinCalibration{};
  stable_rpm = true;
  set_robot_state(ROBOT_ARMED_IDLE);
}
void receive() {
  const int reads_before = IBus.reads;
  ++IBus.cnt_rec;
  now_ms += 10;
  update_channels();
  assert(IBus.reads - reads_before == NUM_CHANNELS);
  assert(IBus.greatest_read == NUM_CHANNELS - 1);
}
void enter_calibration() {
  duty[CH_CONFIG_MODE] = 100;
  update_config_mode();
  assert(!config_mode);
  now_ms += mode_switch_hold_ms - 1;
  update_config_mode();
  assert(!config_mode);
  ++now_ms;
  update_config_mode();
  assert(config_mode && robot_state == ROBOT_CONFIG);
}
void press_save() {
  duty[CH_CONFIG_SAVE] = 0;
  handle_config_save_button();
  now_ms += 10;
  duty[CH_CONFIG_SAVE] = 100;
  handle_config_save_button();
  assert(!wifi_entry_requested());
  now_ms += 10;
  duty[CH_CONFIG_SAVE] = 0;
  handle_config_save_button();
}
int main() {
  assert(NUM_CHANNELS == (SIX_CHANNEL_RADIO ? 6 : 8));
  assert(CH_TRANSLATE_LR == 1 && CH_TRANSLATE_FB == 2);
  assert(CH_SPIN_THROTTLE == 3 && CH_HEADING_YAW == 4 && CH_WIFI_MODE == 6);
  assert(CH_CONFIG_MODE == (SIX_CHANNEL_RADIO ? 5 : 7));
  assert(CH_CONFIG_SAVE == (SIX_CHANNEL_RADIO ? 6 : 8));

  // Six usable iBUS channels are sufficient only in the six-channel layout.
  IBus.frame.fill(0);
  for(int channel = 0; channel < 6; ++channel) IBus.frame[channel] = 1500;
  IBus.frame[CH_SPIN_THROTTLE - 1] = 1000;
  receive();
  assert(rc_status == SIX_CHANNEL_RADIO);
  IBus.frame.fill(1500);
  IBus.frame[CH_SPIN_THROTTLE - 1] = 1647;
  receive();
  assert(rc_status && duty[CH_SPIN_THROTTLE] == 64);
  assert(std::fabs(spin_throttle_input_percent - 64.7f) < .0001f);
  // Every active channel still participates in range validation and failsafe.
  for(int channel = 0; channel < NUM_CHANNELS; ++channel) {
    for(int invalid : {RC_VALID_MIN_US - 1, RC_VALID_MAX_US + 1}) {
      const int prior_value = IBus.frame[channel];
      const unsigned long prior_good_frame = last_valid_rc_frame_ms;
      IBus.frame[channel] = invalid;
      receive();
      assert(!rc_status && last_valid_rc_frame_ms == prior_good_frame);
      assert(duty[CH_SPIN_THROTTLE] == 0 && spin_throttle_input_percent == 0);
      assert(duty[CH_CONFIG_MODE] == 0 && duty[CH_CONFIG_SAVE] == 0);
      assert(duty[CH_WIFI_MODE] == 0);
      IBus.frame[channel] = prior_value;
      receive();
      assert(rc_status);
    }
  }
  now_ms = last_valid_rc_frame_ms + RC_FRAME_TIMEOUT_MS + 1;
  update_channels();
  assert(!rc_status && spin_throttle_input_percent == 0);
  receive();
  assert(rc_status);

  // Mode entry requires a continuous safe hold; interrupted holds restart.
  for(int unsafe = 0; unsafe < 8; ++unsafe) {
    reset_controls();
    duty[CH_CONFIG_MODE] = 100;
    update_config_mode();
    assert(config_entry_high_start_ms != 0);
    if(unsafe == 0) rc_status = false;
    if(unsafe == 1) spin_throttle_input_percent = 6;
    if(unsafe == 2) duty[CH_TRANSLATE_LR] = 0;
    if(unsafe == 3) duty[CH_TRANSLATE_FB] = 0;
    if(unsafe == 4) duty[CH_HEADING_YAW] = 0;
    if(unsafe == 5) motorL = 1;
    if(unsafe == 6) motorR = 1;
    if(unsafe == 7) motor_on = true;
    now_ms += mode_switch_hold_ms;
    update_config_mode();
    assert(!config_mode && config_entry_high_start_ms == 0);
    reset_controls();
    enter_calibration();
  }
  reset_controls();
  rpm = 50000; // An unzeroed stationary accelerometer must not prevent entry.
  const int prior_zero_calls = zero_calls;
  enter_calibration();
  assert(zero_calls == prior_zero_calls + 1);

  // In six-channel mode CH5 never changes spin direction, including entry.
  reset_controls();
  duty[CH_SPIN_DIR] = 100;
  update_spin_direction_input();
  assert(reversed == !SIX_CHANNEL_RADIO);
  if(SIX_CHANNEL_RADIO) {
    duty[CH_SPIN_DIR] = 0;
    update_spin_direction_input();
    assert(!reversed);
  }

  // A shared CH6 already held at calibration entry must be released to capture.
  reset_controls();
  duty[CH_WIFI_MODE] = 100;
  enter_calibration();
  assert(config_save_latched == SIX_CHANNEL_RADIO);
  assert(wifi_switch_release_required == SIX_CHANNEL_RADIO);
  rpm = 1000;
  const int prior_saves = config_saves;
  if(SIX_CHANNEL_RADIO) {
    handle_config_save_button();
    assert(config_stage_press_count == 0 && spin_calibration[0].correction_point_count == 0);
    duty[CH_CONFIG_SAVE] = 40;
    handle_config_save_button();
    assert(config_save_latched);
    duty[CH_CONFIG_SAVE] = 39;
    handle_config_save_button();
    assert(!config_save_latched);
  }
  press_save();
  assert(config_stage_press_count == 1 && spin_calibration[0].correction_point_count == 1);
  assert(config_saves == prior_saves); // Capture is staged until calibration exit.
  assert(!wifi_entry_requested());
  duty[CH_CONFIG_SAVE] = 100;
  handle_config_save_button();
  const int prior_press_count = config_stage_press_count;
  now_ms += 200;
  handle_config_save_button();
  assert(config_stage_press_count == prior_press_count); // Holding is one edge.
  assert(!wifi_entry_requested());

  // A held save on calibration exit cannot become a WiFi request until release.
  duty[CH_WIFI_MODE] = 100;
  duty[CH_CONFIG_MODE] = 0;
  motorL = motorR = rpm = 0;
  update_config_mode();
  assert(!config_mode && config_saves == prior_saves + 1);
  assert(!wifi_entry_requested());
  now_ms += mode_switch_hold_ms;
  assert(wifi_entry_requested() == !SIX_CHANNEL_RADIO);
  if(SIX_CHANNEL_RADIO) {
    duty[CH_WIFI_MODE] = 40;
    assert(!wifi_entry_requested() && wifi_switch_release_required);
    rc_status = false;
    set_safe_channels(); // Failsafe's synthetic CH6-low must not rearm WiFi.
    assert(!wifi_entry_requested() && wifi_switch_release_required);
    rc_status = true;
    duty[CH_WIFI_MODE] = 39;
    assert(!wifi_entry_requested() && !wifi_switch_release_required);
    duty[CH_WIFI_MODE] = 100;
    assert(!wifi_entry_requested());
    now_ms += mode_switch_hold_ms - 1;
    assert(!wifi_entry_requested());
    ++now_ms;
    assert(wifi_entry_requested());
  }

  // Three presses advance only after their window; five clear instead.
  reset_controls();
  enter_calibration();
  rpm = 1000;
  for(int press = 0; press < 3; ++press) press_save();
  assert(config_calibration_stage == CONFIG_STAGE_RPM);
  now_ms = config_stage_press_start_ms + config_stage_advance_window_ms;
  handle_config_save_button();
  assert(config_calibration_stage == CONFIG_STAGE_RPM);
  ++now_ms;
  handle_config_save_button();
  assert(config_calibration_stage == CONFIG_STAGE_HEADING);
  assert(!wifi_entry_requested());
  reset_controls();
  enter_calibration();
  spin_calibration[0].offset = 1.1f;
  spin_calibration[0].led_heading_offset_deg = 123;
  rpm = 1000;
  for(int press = 0; press < 5; ++press) press_save();
  assert(config_calibration_stage == CONFIG_STAGE_RPM);
  assert(config_stage_press_count == 0 && config_stage_press_start_ms == 0);
  assert(spin_calibration[0].correction_point_count == 0);
  assert(spin_calibration[0].offset == 1 && spin_calibration[0].led_heading_offset_deg == 123);
  now_ms += config_stage_advance_window_ms + 1;
  handle_config_save_button();
  assert(config_calibration_stage == CONFIG_STAGE_RPM && !wifi_entry_requested());

  // WiFi retains all of its stopped/centered/RC/RPM guards in either layout.
  for(int unsafe = 0; unsafe < 9; ++unsafe) {
    reset_controls();
    duty[CH_WIFI_MODE] = 100;
    assert(!wifi_entry_requested());
    if(unsafe == 0) rc_status = false;
    if(unsafe == 1) spin_throttle_input_percent = 6;
    if(unsafe == 2) duty[CH_TRANSLATE_LR] = 0;
    if(unsafe == 3) duty[CH_TRANSLATE_FB] = 0;
    if(unsafe == 4) duty[CH_HEADING_YAW] = 0;
    if(unsafe == 5) motorL = 1;
    if(unsafe == 6) motorR = 1;
    if(unsafe == 7) motor_on = true;
    if(unsafe == 8) rpm = wifi_entry_max_rpm;
    now_ms += mode_switch_hold_ms;
    assert(!wifi_entry_requested() && wifi_entry_high_start_ms == 0);
    reset_controls();
    duty[CH_WIFI_MODE] = 100;
    assert(!wifi_entry_requested());
    now_ms += mode_switch_hold_ms - 1;
    assert(!wifi_entry_requested());
    ++now_ms;
    assert(wifi_entry_requested());
  }
  wifi_mode_active = true;
  rc_status = false;
  duty[CH_WIFI_MODE] = 0;
  service_wifi_mode();
  assert(wifi_mode_active && motorL == 0 && motorR == 0);
  rc_status = true;
  duty[CH_WIFI_MODE] = 100;
  service_wifi_mode();
  assert(wifi_mode_active);
  duty[CH_WIFI_MODE] = 50;
  service_wifi_mode();
  assert(!wifi_mode_active && wifi_exits == 1);

  // CH6 never boosts tank drive; six-channel mode has no boost input.
  reset_controls();
  set_robot_state(ROBOT_TANK);
  duty[CH_TRANSLATE_FB] = 100;
  duty[CH_WIFI_MODE] = 100;
  tank_drive();
  assert(motorL == -100 && motorR == 100 && !tank_boost_active);
  if(SIX_CHANNEL_RADIO) {
    tank_boost_active = tank_boost_sampled = true;
    tank_boost_last_sample_ms = now_ms;
    tank_drive();
    assert(!tank_boost_active && !tank_boost_sampled && tank_boost_last_sample_ms == 0);
    assert(motorL == -100 && motorR == 100);
  } else {
    duty[CH_CONFIG_SAVE] = 100;
    now_ms += TANK_BOOST_SAMPLE_INTERVAL_MS;
    tank_drive();
    assert(tank_boost_active && motorL == -999 && motorR == 999);
  }
  std::printf("PASS: %d-channel mapping, RC validation/failsafe, calibration hold/capture/gestures, shared-switch release, WiFi safety/exit, direction and tank controls\n", NUM_CHANNELS);
}
'''
    cpp = build / "tests.cpp"
    cpp.write_text(source)
    for channels in (8, 6):
        exe = build / (f"radio-{channels}-tests.exe" if os.name == "nt" else
                       f"radio-{channels}-tests")
        command = [args.compiler]
        if Path(args.compiler).stem.lower() == "zig":
            command += ["c++"]
            if os.name == "nt":
                command += ["-target", "x86_64-windows-gnu"]
        command += ["-std=c++17", "-Wall", "-Wextra", "-Werror",
                    f"-DVIBEMELT_RADIO_CHANNELS={channels}", "-I", str(FIRMWARE),
                    str(cpp), "-o", str(exe)]
        subprocess.run(command, check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
