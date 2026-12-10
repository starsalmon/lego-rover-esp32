#include <Arduino.h>
#include <stdint.h>
#include <esp_system.h>
#include <micro_ros_platformio.h>
#include <WiFi.h>
#include "wifi_roam.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <Preferences.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/ping.h>
#include <geometry_msgs/msg/twist.h>
#include <limits>
#include <math.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/range.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/u_int8.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/u_int32.h>
#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/string.h>

#include "drive.h"
#include "heading_hold.h"
#include "imu_axes.h"
#include "motion_detect.h"
#include "mpu.h"
#include "rover_board_power.h"
#include "status_led.h"
#include "rover_diag.h"
#if defined(ROVER_MICROROS_WIFI) && defined(ENABLE_PS4_ESPNOW)
#include "rover_ps4_espnow.h"
#endif
#include "rover_cmd_mix.h"

// TEST: wheel sensors direct on the sonar pins. Ring and sonar stay off.
static volatile uint32_t direct_left_ticks = 0;
static volatile int32_t direct_left_ticks_signed = 0;
static volatile int8_t wheel_dir_l = 0;
static volatile int8_t wheel_dir_r = 0;
static bool g_encoder_isr_ok = false;
static volatile uint32_t direct_right_ticks = 0;
static volatile int32_t direct_right_ticks_signed = 0;
static void IRAM_ATTR direct_left_isr() {
  direct_left_ticks++;
  const int8_t d = wheel_dir_l;
  if (d > 0) {
    direct_left_ticks_signed++;
  } else if (d < 0) {
    direct_left_ticks_signed--;
  }
}
static void IRAM_ATTR direct_right_isr() {
  direct_right_ticks++;
  const int8_t d = wheel_dir_r;
  if (d > 0) {
    direct_right_ticks_signed++;
  } else if (d < 0) {
    direct_right_ticks_signed--;
  }
}

#ifdef ROVER_TDISPLAY_S3
#include "battery.h"
#include "rover_batt_http.h"
#include "estop.h"
#include "rover_button_events.h"
#include "rover_go_button.h"
#include "rover_display.h"
#include "rover_ota.h"
#include "rover_pins_s3.h"
#if defined(ROVER_MCP_IR)
#include "rover_mcp_ir.h"
#endif
#include "rover_pca9685.h"
#include "fleet_ir_proto.h"
#include "fleet_ir_ping.h"
#include "fleet_ir_rx.h"
#include "ir_tx.h"
#if defined(ROVER_SONAR)
#include "rover_sonar.h"
#include "ultrasonic.h"
#endif
#if defined(ROVER_VL53L)
#include "rover_vl53.h"
#endif
#if defined(ROVER_VL53L8)
#include "rover_vl53l8.h"
#endif
#if defined(ROVER_PERIPH)
#include "rover_periph.h"
#include "rover_boot_beep.h"
#endif
#endif

#ifndef DIR_L
#define DIR_L 0
#define PWM_L 1
#define DIR_R 3
#define PWM_R 2
#define MPU_SDA 8
#define MPU_SCL 9
#define PI_UART_RX 20
#define PI_UART_TX 21
#endif

#ifndef PI_UART_PORT
#define PI_UART_PORT 0
#endif
#ifndef PI_UART_BAUD
#define PI_UART_BAUD 460800
#endif

#ifndef STATUS_LED_PIN
#define STATUS_LED_PIN 10
#endif

static HardwareSerial PiSerial(PI_UART_PORT);

static rcl_allocator_t allocator;
static rclc_support_t support;
static rcl_node_t node;
static rcl_subscription_t sub;
static rcl_subscription_t session_sub;
static rcl_subscription_t heartbeat_sub;
#if defined(ROVER_DRIVE_ONLY) && defined(ROVER_PERIPH)
// Ring distance colours from the Pro S3 ToF topics (drive board has no local ToF).
#define RING_REMOTE_TOF 1
static rcl_subscription_t ring_l8_sub, ring_tl_sub, ring_tr_sub, ring_rear_sub;
static std_msgs__msg__Float32MultiArray ring_l8_msg;
static float ring_l8_buf[8];
static std_msgs__msg__MultiArrayDimension ring_l8_dim_buf[1];
static char ring_l8_label_buf[8];
static sensor_msgs__msg__Range ring_tl_msg, ring_tr_msg;
static char ring_tl_frame[24], ring_tr_frame[24];
static volatile bool ring_l8_pending = false;
static float ring_l8_data[8];
static float ring_l8_prev[8] = {};
static volatile uint32_t ring_l8_change_ms = 0;
static volatile float ring_side_l = -1.0f, ring_side_r = -1.0f;
static volatile bool ring_side_pending = false;
static float ring_rear_m[3] = {-1.0f, -1.0f, -1.0f};
static uint32_t ring_rear_ms = 0;
static uint32_t ring_status_ms = 0;
static volatile bool ring_status_pending = false;
static std_msgs__msg__Float32MultiArray ring_status_msg;
static float ring_status_buf[16];
static uint32_t ring_l8_rx = 0, ring_side_rx = 0, ring_l8_last_ms = 0;
static bool ring_pca_ok = false;
static float ring_l8_frames = 0;
static uint32_t ring_tl_last_ms = 0, ring_tr_last_ms = 0;
static bool ring_tl_valid = false, ring_tr_valid = false;
static bool ring_health_flags = false;
static bool ring_lidar_dev_ok = false, ring_l8_dev_ok = false;
static bool ring_tl_dev_ok = false, ring_tr_dev_ok = false;
#endif
#if defined(ROVER_SONAR)
static rcl_subscription_t sonar_cal_sweep_sub;
#endif
static rcl_publisher_t imu_pub;
static rcl_publisher_t drive_diag_pub;
static std_msgs__msg__String drive_diag_msg;
// /rover/drive_diag is BEST_EFFORT. On this board the micro-ROS custom transport MTU is 512 and the
// best-effort output stream is one MTU with no fragmentation, so a message that does not fit is silently
// dropped. The old single line was ~493 chars idle and grew past the MTU once driving (signed lin/ang/tgt/cur,
// longer counters), so drive_diag vanished exactly when it mattered (2026-12-07). It is now two lines per
// second, part=h (health/Wi-Fi) and part=d (drive/ticks/PS4), each capped at DRIVE_DIAG_MAX chars.
static constexpr int DRIVE_DIAG_MAX = 440;
static char drive_diag_buf[DRIVE_DIAG_MAX + 1];
static uint32_t imu_retry_count = 0;
static uint32_t tick_pub_count = 0;
static rcl_publisher_t bump_pub;
static rcl_publisher_t stall_pub;
static rcl_publisher_t button_pub;
static rcl_publisher_t button_event_pub;
static rcl_publisher_t drive_mode_pub;
static rcl_publisher_t battery_pub;
#if defined(ROVER_TDISPLAY_S3) && defined(ROVER_MCP_IR)
static rcl_publisher_t wheel_l_ticks_pub;
static rcl_publisher_t wheel_r_ticks_pub;
static rcl_publisher_t wheel_l_ticks_signed_pub;
static rcl_publisher_t wheel_r_ticks_signed_pub;
static rcl_publisher_t ir_detected_pub;
static rcl_publisher_t ir_peer_pub;
#endif
static rcl_publisher_t sonar_range_pub;
static rcl_publisher_t sonar_pan_pub;
static rcl_publisher_t sonar_avoid_pub;
static rcl_publisher_t sonar_escape_event_pub;
static rcl_publisher_t sonar_escape_turn_pub;
static rcl_publisher_t sonar_escape_best_deg_pub;
static rcl_publisher_t sonar_escape_best_m_pub;
#if defined(ROVER_VL53L)
static rcl_publisher_t tof_left_pub;
static rcl_publisher_t tof_right_pub;
#endif
#if defined(ROVER_VL53L8)
static rcl_publisher_t tof_front_pub;
static rcl_publisher_t tof_front_left_pub;
static rcl_publisher_t tof_front_right_pub;
static rcl_publisher_t tof_l8_cols_pub;
#endif
static rcl_subscription_t servo_angle_sub;
static rclc_executor_t executor;
static geometry_msgs__msg__Twist cmd_msg;
static sensor_msgs__msg__Imu imu_msg;
static std_msgs__msg__Bool bump_msg;
static std_msgs__msg__Bool stall_msg;
static std_msgs__msg__Bool button_msg;
static std_msgs__msg__UInt8 button_event_msg;
static std_msgs__msg__UInt8 drive_mode_msg;
static std_msgs__msg__Float32 battery_msg;
static std_msgs__msg__Float32 servo_angle_msg;
static std_msgs__msg__UInt32 wheel_l_ticks_msg;
static std_msgs__msg__UInt32 wheel_r_ticks_msg;
static std_msgs__msg__Int32 wheel_l_ticks_signed_msg;
static std_msgs__msg__Int32 wheel_r_ticks_signed_msg;
static std_msgs__msg__Bool ir_detected_msg;
static std_msgs__msg__UInt8 ir_peer_msg;
static sensor_msgs__msg__Range sonar_range_msg;
static std_msgs__msg__Float32 sonar_pan_msg;
static std_msgs__msg__Bool sonar_avoid_msg;
static std_msgs__msg__UInt8 sonar_escape_event_msg;
static std_msgs__msg__Float32 sonar_escape_turn_msg;
static std_msgs__msg__Float32 sonar_escape_best_deg_msg;
static std_msgs__msg__Float32 sonar_escape_best_m_msg;
#if defined(ROVER_VL53L)
static sensor_msgs__msg__Range tof_left_msg;
static sensor_msgs__msg__Range tof_right_msg;
#endif
#if defined(ROVER_VL53L8)
static sensor_msgs__msg__Range tof_front_msg;
static sensor_msgs__msg__Range tof_front_left_msg;
static sensor_msgs__msg__Range tof_front_right_msg;
static std_msgs__msg__Float32MultiArray tof_l8_cols_msg;
static float tof_l8_cols_data[8];
#endif
static std_msgs__msg__Bool session_msg;
static std_msgs__msg__UInt32 heartbeat_msg;
static rcl_subscription_t speaker_sub;
static std_msgs__msg__UInt32 speaker_msg;
static void on_speaker(const void *msgin);
#if defined(ROVER_SONAR)
static std_msgs__msg__Bool sonar_cal_sweep_msg;
#endif

static SmoothDrive drv;

static void update_wheel_tick_dirs() {
  const float cl = drv.cur_left();
  const float cr = drv.cur_right();
  if (fabsf(cl) > 0.04f) {
    wheel_dir_l = (cl > 0.0f) ? 1 : -1;
  }
  if (fabsf(cr) > 0.04f) {
    wheel_dir_r = (cr > 0.0f) ? 1 : -1;
  }
}

static Mpu6050 mpu;
static HeadingHold heading;
static MotionDetect motion;
static StatusLed status_led;

#ifdef ROVER_TDISPLAY_S3
static BatteryMonitor battery;
static EStop estop;
static GoButton go_button;
static RoverDisplay display;
static RoverOta ota;
static RoverUiData ui;
static volatile uint32_t stall_block_until = 0;
static volatile uint32_t diag_stall_count = 0;
static volatile uint32_t diag_bump_count = 0;
static volatile uint32_t diag_cmd_count = 0;
static volatile uint32_t diag_cmd_drop = 0;
static bool pi_session_sub_value = false;
static uint32_t last_pi_traffic_ms = 0;
static bool bridge_live_latched = false;
static uint32_t ros_connected_at_ms = 0;
static bool mode_menu_open = false;
static bool power_menu_open = false;
static RoverDriveMode selected_drive_mode = kDriveExplore;
static RoverPowerAction selected_power_action = kPowerShutdown;
#endif

#if defined(ROVER_TDISPLAY_S3) && defined(ROVER_MCP_IR)
static RoverMcpIr mcp_ir;
static bool ir_wheels_on = false;
static I2cScanResult ir_i2c_scan;
static uint32_t last_ir_retry_ms = 0;
static uint32_t last_ir_scan_ms = 0;
#endif

#ifdef ROVER_TDISPLAY_S3
static RoverPca9685 pca9685;
static IrTx ir_beacon;
static FleetIrRx fleet_ir_rx;
static FleetIrPing fleet_ir_ping;
#if defined(ROVER_SONAR)
static Ultrasonic sonar;
static RoverSonar rover_sonar;
static TaskHandle_t pan_task_handle = nullptr;
#endif
#if defined(ROVER_VL53L)
static RoverVl53 side_tof;
#endif
#if defined(ROVER_VL53L8)
static RoverVl53L8 front_tof;
#endif
#if defined(ROVER_PERIPH)
RoverPeriph rover_periph;
static void on_speaker(const void *msgin) {
#if defined(ROVER_PERIPH)
  rover_periph.play_code(((const std_msgs__msg__UInt32 *)msgin)->data);
#else
  (void)msgin;
#endif
}
static bool periph_ready_played = false;
#endif
#endif

#ifdef ROVER_TDISPLAY_S3
static char boot_reason_buf[24] = {};
static uint32_t boot_reason_until_ms = 0;
#endif

static float last_lin = 0, last_ang = 0;
static uint32_t last_drive_ms = 0;
#if defined(ROVER_MICROROS_WIFI) && defined(ENABLE_PS4_ESPNOW)
static portMUX_TYPE cmd_twist_mux = portMUX_INITIALIZER_UNLOCKED;
#endif
static uint32_t last_uros_ping_ms = 0;
#if defined(ROVER_VL53L) || defined(ROVER_VL53L8)
static TaskHandle_t tof_task_handle = nullptr;
#endif
static TaskHandle_t safety_drive_task_handle = nullptr;
static float last_heading_trim = 0.0f;
static float last_imu_yaw_deg = 0.0f;
static float last_imu_gz_dps = 0.0f;
static float last_imu_az_g = 0.0f;
static float last_imu_ax = 0.0f;
static float last_imu_ay = 0.0f;
static float last_imu_gx = 0.0f;
static float last_imu_gy = 0.0f;
static float last_imu_gz = 0.0f;
static float last_yaw_rate = 0.0f;
static bool last_imu_ok = false;
static bool imu_rest_logged = false;
// micro-ROS rcl_publish / executor are not re-entrant across tasks.
static SemaphoreHandle_t uros_mu = nullptr;
// HeadingHold update (imu task) vs correct/disarm (main / callbacks).
static SemaphoreHandle_t heading_mu = nullptr;
static TaskHandle_t imu_diag_task_handle = nullptr;
// Defer heavy/ROS/Serial work from imu_diag to loop() — avoids stack blowups +
// cross-task force_stop / periph / Serial from the high-rate task.
static volatile bool imu_bump_pending = false;
static volatile bool imu_stall_pending = false;
// Defer DIAG Serial/UDP emit to loop() so imu_diag stays on its 25 ms tick.
static volatile bool imu_diag_line_pending = false;
static RoverDiagSample imu_diag_line_sample{};
#if defined(ROVER_PERIPH) && defined(ROVER_VL53L8)
static volatile bool l8_cols_pending = false;
static float l8_cols_pending_data[8] = {};
static uint32_t l8_cols_pending_ms = 0;
#endif
static volatile bool tof_soft_reinit_busy = false;
#if defined(ROVER_SONAR)
static bool sonar_drive_override = false;
static float sonar_drive_lin = 0.0f;
static float sonar_drive_ang = 0.0f;
static bool session_cal_sweep_triggered = false;
static bool sonar_scan_hold_logged = false;
static uint32_t sonar_cal_summary_until_ms = 0;
static bool sonar_cal_was_active = false;
static bool go_cal_sweep_pending = false;

static bool explore_motion_armed() {
  return pi_session_sub_value || go_cal_sweep_pending ||
         (millis() - last_drive_ms < 1500);
}

static bool sonar_scan_hold() {
  // Rear pan must not pin the motors. Aft cal_sweep is a map, not a stop.
  return false;
}

static void update_session_cal_sweep(uint32_t now_ms) {
  const bool cal_active = rover_sonar.cal_sweep_active();
  if (sonar_cal_was_active && !cal_active) {
    sonar_cal_summary_until_ms = now_ms + 30000;
    go_cal_sweep_pending = false;
    rover_diag_ckpt(kCkptCalDone, rover_sonar.cal_snap_count());
    rover_diag_event("cal_done snaps=%u", rover_sonar.cal_snap_count());
  }
  sonar_cal_was_active = cal_active;

  if (!explore_motion_armed()) {
    session_cal_sweep_triggered = false;
    sonar_scan_hold_logged = false;
    sonar_cal_summary_until_ms = 0;
    sonar_cal_was_active = false;
    go_cal_sweep_pending = false;
    rover_sonar.set_cal_sweep(false);
    rover_sonar.set_pan_scan_enabled(false);
    return;
  }
  // Tail sonar is for reversing. Do not ping or sweep while driving forward.
  rover_sonar.set_pan_scan_enabled(last_lin < -0.04f);
  if (!session_cal_sweep_triggered && !rover_sonar.cal_sweep_active()) {
    if (go_cal_sweep_pending) {
      rover_sonar.set_cal_sweep(true);
      session_cal_sweep_triggered = true;
      go_cal_sweep_pending = false;
      rover_diag_event("cal_start");
    }
  }
  if (sonar_scan_hold()) {
    if (!sonar_scan_hold_logged) {
      sonar_scan_hold_logged = true;
      rover_diag_event("cal_hold motors=off");
    }
  } else if (sonar_scan_hold_logged) {
    sonar_scan_hold_logged = false;
    rover_diag_event("cal_hold motors=on");
  }
}
#endif

static const char *reset_reason_str(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON:
      return "power-on";
    case ESP_RST_EXT:
      return "external";
    case ESP_RST_SW:
      return "software";
    case ESP_RST_PANIC:
      return "panic";
    case ESP_RST_INT_WDT:
      return "int_wdt";
    case ESP_RST_TASK_WDT:
      return "task_wdt";
    case ESP_RST_WDT:
      return "wdt";
    case ESP_RST_DEEPSLEEP:
      return "deepsleep";
    case ESP_RST_BROWNOUT:
      return "brownout";
    case ESP_RST_SDIO:
      return "sdio";
    default:
      return "unknown";
  }
}

enum class RosState { kWaitAgent, kConnect, kConnected, kDisconnect };

static RosState ros_state = RosState::kWaitAgent;
static bool entities_ok = false;
// support_ok: rclc_support_init succeeded (session exists) even if later entity
// creation failed. destroy_entities must tear that partial state down too.
static bool support_ok = false;
// Executor handles: 8 subscriptions in use (session, cmd_vel, heartbeat,
// servo/status, 3x ring ToF, speaker). metas/colcon_rover.meta allows 12
// subscriptions; keep the executor at the same 12 so neither is at its limit.
#ifndef ROVER_UROS_EXEC_HANDLES
#define ROVER_UROS_EXEC_HANDLES 12
#endif
#ifndef ROVER_UROS_PING_PERIOD_MS
#define ROVER_UROS_PING_PERIOD_MS 200
#endif
#ifndef ROVER_UROS_PING_MS
#define ROVER_UROS_PING_MS 200
#endif
#ifndef ROVER_UROS_PING_MISS
#define ROVER_UROS_PING_MISS 6
#endif
// The XRCE session is not thread-safe. Ping must hold uros_mu like every other
// rcl/rmw call; if the session is busy (another task mid-publish) skip this ping
// instead of counting a miss.
#ifndef ROVER_UROS_PING_LOCK_MS
#define ROVER_UROS_PING_LOCK_MS 30
#endif
// Subscription data from the agent (/rover/session 20 Hz, /rover/heartbeat 2 Hz)
// proves the session is alive even when a single pong goes missing.
#ifndef ROVER_UROS_RX_LIVE_MS
#define ROVER_UROS_RX_LIVE_MS 1000
#endif
// Hard cap: reconnect after this many failed pings in a row even with inbound data.
#ifndef ROVER_UROS_PING_FAIL_HARD
#define ROVER_UROS_PING_FAIL_HARD (ROVER_UROS_PING_MISS * 4)
#endif
// Reliable /imu/data publish runs the session until the agent ACKs (default up to
// 1000 ms) while holding uros_mu. Keep that short; unacked samples are still
// retransmitted by the reliable stream.
#ifndef ROVER_UROS_IMU_PUB_TIMEOUT_MS
#define ROVER_UROS_IMU_PUB_TIMEOUT_MS 50
#endif
static uint16_t uros_ping_fail_streak = 0;
static uint8_t uros_ping_miss = 0;
static uint32_t uros_diag_up = 0, uros_diag_lost = 0, uros_diag_fail = 0,
                uros_diag_miss_total = 0;
static int uros_diag_fail_line = 0, uros_diag_fail_rc = 0;

#define RCCHECK(fn) \
  { \
    rcl_ret_t rc = fn; \
    if (rc != RCL_RET_OK) { \
      uros_diag_fail_line = __LINE__; \
      uros_diag_fail_rc = (int)rc; \
      Serial.printf("micro-ROS init failed rc=%d at %s:%d\n", (int)rc, __FILE__, \
                    __LINE__); \
      return false; \
    } \
  }
static bool uros_lock(TickType_t ticks = pdMS_TO_TICKS(40)) {
  if (uros_mu == nullptr) {
    return true;
  }
  return xSemaphoreTakeRecursive(uros_mu, ticks) == pdTRUE;
}
static void uros_unlock() {
  if (uros_mu != nullptr) {
    xSemaphoreGiveRecursive(uros_mu);
  }
}
static bool heading_lock(TickType_t ticks = pdMS_TO_TICKS(20)) {
  if (heading_mu == nullptr) {
    return true;
  }
  return xSemaphoreTakeRecursive(heading_mu, ticks) == pdTRUE;
}
static void heading_unlock() {
  if (heading_mu != nullptr) {
    xSemaphoreGiveRecursive(heading_mu);
  }
}

#define RCSOFTCHECK(fn) \
  { \
    if (uros_lock()) { \
      rcl_ret_t rc = fn; \
      (void)rc; \
      uros_unlock(); \
    } \
  }

void on_cmd(const void *msgin);

#ifdef ROVER_TDISPLAY_S3
void on_servo_angle(const void *msgin) {
#if defined(RING_REMOTE_TOF)
  // Drive-only: Pro S3 /rover/tof/status (pca_ok + device health flags).
  const auto *m = static_cast<const std_msgs__msg__Float32MultiArray *>(msgin);
  if (m->data.size >= 3) {
    ring_status_ms = millis();
    ring_status_pending = true;
    ring_pca_ok = m->data.data[2] >= 0.5f;
    if (m->data.size >= 7) ring_l8_frames = m->data.data[6];
    if (m->data.size >= 15) {
      ring_lidar_dev_ok = m->data.data[11] >= 0.5f;
      ring_l8_dev_ok = m->data.data[12] >= 0.5f;
      ring_tl_dev_ok = m->data.data[13] >= 0.5f;
      ring_tr_dev_ok = m->data.data[14] >= 0.5f;
      ring_health_flags = true;
    }
  }
  return;
#endif
  (void)msgin;
  // Pan lives on PCA ch 0 via rover_sonar — don't fight it from this topic.
}
#endif

void on_session(const void *msgin) {
  const auto *m = static_cast<const std_msgs__msg__Bool *>(msgin);
  const bool prev = pi_session_sub_value;
  pi_session_sub_value = m->data;
  last_pi_traffic_ms = millis();
  bridge_live_latched = true;
  if (prev != pi_session_sub_value) {
    rover_diag_event("session %s", pi_session_sub_value ? "on" : "off");
    if (!pi_session_sub_value) {
      drv.set_target(0.0f, 0.0f);
      last_lin = 0.0f;
      last_ang = 0.0f;
      if (heading_lock()) {
        heading.disarm();
        heading_unlock();
      }
#if defined(ROVER_SONAR)
      rover_sonar.set_cal_sweep(false);
      rover_sonar.set_pan_scan_enabled(false);
#endif
    }
#if defined(ROVER_PERIPH)
    rover_periph.notify_session(pi_session_sub_value);
#endif
  }
}

#if defined(ROVER_TDISPLAY_S3) && defined(ROVER_SONAR)
void on_sonar_cal_sweep(const void *msgin) {
  const auto *m = static_cast<const std_msgs__msg__Bool *>(msgin);
  rover_sonar.set_cal_sweep(m->data);
}
#endif

#if defined(RING_REMOTE_TOF)
static void on_ring_l8(const void *msgin) {
  const auto *m = static_cast<const std_msgs__msg__Float32MultiArray *>(msgin);
  const size_t n = m->data.size < 8 ? m->data.size : 8;
  for (size_t i = 0; i < 8; i++) ring_l8_data[i] = (i < n) ? m->data.data[i] : -1.0f;
  bool same = true;
  for (size_t i = 0; i < 8; i++) {
    if (ring_l8_data[i] != ring_l8_prev[i]) same = false;
    ring_l8_prev[i] = ring_l8_data[i];
  }
  if (!same) ring_l8_change_ms = millis();   // frozen (bit-identical) frames don't count as fresh
  ring_l8_pending = true;
  ring_l8_rx++;
  ring_l8_last_ms = millis();
}
static void on_ring_tl(const void *msgin) {
  const auto *m = static_cast<const sensor_msgs__msg__Range *>(msgin);
  ring_side_l = (m->range > 0.0f && m->range < m->max_range) ? m->range : -1.0f;
  ring_tl_last_ms = millis();
  ring_tl_valid = true;  // a published Range is enough; no-target / out of range is healthy
  ring_side_pending = true;
  ring_side_rx++;
}
static void on_ring_tr(const void *msgin) {
  const auto *m = static_cast<const sensor_msgs__msg__Range *>(msgin);
  ring_side_r = (m->range > 0.0f && m->range < m->max_range) ? m->range : -1.0f;
  ring_tr_last_ms = millis();
  ring_tr_valid = true;
  ring_side_pending = true;
  ring_side_rx++;
}
static std_msgs__msg__Float32MultiArray ring_rear_msg;
static float ring_rear_buf[3];
static void on_ring_rear(const void *msgin) {
  const auto *m = static_cast<const std_msgs__msg__Float32MultiArray *>(msgin);
  for (uint8_t i = 0; i < 3; i++) {
    ring_rear_m[i] = (m->data.size > i) ? m->data.data[i] : -1.0f;
  }
  ring_rear_ms = millis();
}
#endif
void on_heartbeat(const void *msgin) {
  (void)msgin;
  // Session state comes only from /rover/session — do NOT mirror the
  // heartbeat driving bit into pi_session_sub_value (that cleared session
  // whenever the rover slowed/stopped and killed pan scan + UI explore mode).
  last_pi_traffic_ms = millis();
  bridge_live_latched = true;
}

static void spin_ros_input() {
  if (ros_state != RosState::kConnected) return;
  // Idle used to burn 8x5ms (~40ms) every loop; that alone capped rates ~3 Hz.
  // Keep cmd_vel responsive when session/driving; stay light when parked.
  constexpr uint32_t CMD_TIMEOUT_MS = 400;
  const bool driving = (millis() - last_drive_ms) <= CMD_TIMEOUT_MS;
  const bool active = pi_session_sub_value || driving;
  const int spins = active ? 3 : 1;
  const int spin_ms = active ? 3 : 2;
  if (!uros_lock()) return;
  for (int i = 0; i < spins; i++) {
    rcl_ret_t rc = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(spin_ms));
    (void)rc;
  }
  uros_unlock();
}

static void update_pi_bridge_state(uint32_t now) {
  (void)now;
  ui.pi_bridge_live = (ros_state == RosState::kConnected);
  ui.session_active = ui.pi_bridge_live && pi_session_sub_value;
  bridge_live_latched = ui.pi_bridge_live;
}

static bool drive_blocked() {
#ifdef ROVER_TDISPLAY_S3
  if (estop.active()) return true;
  if (battery.critical()) return true;
  if (millis() < stall_block_until) return true;
#endif
  return false;
}

#ifdef ROVER_TDISPLAY_S3
static void publish_button_event(uint8_t code) {
  if (ros_state != RosState::kConnected) return;
  button_event_msg.data = code;
  RCSOFTCHECK(rcl_publish(&button_event_pub, &button_event_msg, NULL));
  Serial.printf("EVENT button_event -> %u\n", (unsigned)code);
}

static void publish_drive_mode() {
  if (ros_state != RosState::kConnected) return;
  drive_mode_msg.data = static_cast<uint8_t>(selected_drive_mode);
  RCSOFTCHECK(rcl_publish(&drive_mode_pub, &drive_mode_msg, NULL));
  Serial.printf("EVENT drive_mode -> %s\n", drive_mode_label(selected_drive_mode));
}

static void cycle_drive_mode() {
  selected_drive_mode = static_cast<RoverDriveMode>(
    (static_cast<uint8_t>(selected_drive_mode) + 1) % kDriveModeCount);
  publish_drive_mode();
  publish_button_event(kBtnMenuCycle);
}

static void cycle_power_action() {
  selected_power_action = static_cast<RoverPowerAction>(
    (static_cast<uint8_t>(selected_power_action) + 1) % kPowerActionCount);
  publish_button_event(kBtnMenuCycle);
}

static void confirm_power_action() {
  power_menu_open = false;
  switch (selected_power_action) {
    case kPowerShutdown:
      publish_button_event(kBtnPowerShutdown);
      break;
    case kPowerReboot:
      publish_button_event(kBtnPowerReboot);
      break;
    default:
      publish_button_event(kBtnGoLong);
      break;
  }
}

static uint32_t menu_saved_flash_until = 0;
static uint32_t key_flash_until = 0;
static uint32_t button_priority_until = 0;

#if defined(ROVER_SONAR)
static char ui_note_buf[64] = {};
static uint32_t ui_note_until_ms = 0;
static Preferences prefs;
static bool prefs_ok = false;

// Declared later in this file.
static void force_stop(const char *reason);

static float read_stable_range_m(uint32_t timeout_ms,
                                 float eps_m,
                                 uint8_t need_samples,
                                 float *out_range_m) {
  uint32_t t0 = millis();
  float last = -1.0f;
  uint8_t stable = 0;
  float best = -1.0f;
  while (millis() - t0 < timeout_ms) {
    const float r = sonar.read_range_m();
    if (r > 0.0f) {
      best = r;
      if (last > 0.0f && fabsf(r - last) <= eps_m) {
        stable++;
      } else {
        stable = 0;
      }
      last = r;
      if (stable + 1 >= need_samples) {
        if (out_range_m) {
          *out_range_m = best;
        }
        return best;
      }
    } else {
      stable = 0;
      last = -1.0f;
    }
    // Keep micro-ROS responsive while we bench-calibrate.
    spin_ros_input();
#if defined(ROVER_PERIPH)
    rover_periph.tick(millis());
#endif
  }
  if (out_range_m) {
    *out_range_m = best;
  }
  return best;
}

static uint32_t measure_pan_settle_ms(float target_deg,
                                      float eps_m = 0.03f,
                                      uint8_t need_samples = 3,
                                      uint32_t timeout_ms = 2500) {
  const uint32_t t0 = millis();
  rover_sonar.set_pan_deg(target_deg);
  float out = -1.0f;
  (void)read_stable_range_m(timeout_ms, eps_m, need_samples, &out);
  return millis() - t0;
}

static void run_pan_timing_cal(uint32_t now_ms) {
  (void)now_ms;

  // Safety: never run during an active driving session.
  if (pi_session_sub_value) {
    return;
  }

  rover_diag_event("pan_cal start");

  // Stop wheels, stop any scan mode.
  force_stop("pan_cal");
  rover_sonar.set_cal_sweep(false);
  rover_sonar.set_pan_scan_enabled(false);

  // Pause the dedicated pan task so this routine exclusively owns pan writes.
  if (pan_task_handle) {
    vTaskSuspend(pan_task_handle);
  }

  // Move to center and allow a quick settle.
  rover_sonar.set_pan_deg(90.0f);
  delay(220);

  // User setup: front open; obstacle hard-left (0°) and hard-right (180°).
  const uint32_t left_ms = measure_pan_settle_ms(0.0f);
  delay(120);
  const uint32_t right_ms = measure_pan_settle_ms(180.0f);
  delay(120);
  rover_sonar.set_pan_deg(90.0f);

  if (pan_task_handle) {
    vTaskResume(pan_task_handle);
  }

  const float ms_per_deg = fmaxf(static_cast<float>(left_ms), static_cast<float>(right_ms)) / 90.0f;
  rover_sonar.set_cal_ms_per_deg(ms_per_deg);
  if (prefs_ok) {
    prefs.putFloat("pan_ms_deg", ms_per_deg);
    prefs.putUInt("pan_left_ms", left_ms);
    prefs.putUInt("pan_right_ms", right_ms);
  }

  snprintf(ui_note_buf, sizeof(ui_note_buf), "PAN CAL L=%lums R=%lums (%.2fms/deg)",
           static_cast<unsigned long>(left_ms), static_cast<unsigned long>(right_ms), ms_per_deg);
  ui_note_until_ms = millis() + 15000;
  rover_diag_event("%s", ui_note_buf);

  // Short confirm.
#if defined(ROVER_PERIPH)
  rover_periph.play(RoverPeriph::kMelodyMenuDone);
#endif
}
#endif

static void flash_key_feedback(uint32_t now_ms) {
  key_flash_until = now_ms + 220;
  button_priority_until = now_ms + 500;
}

static void handle_go_button_event(RoverButtonEvent ev, uint32_t now_ms) {
  if (ev == kBtnNone) return;
  flash_key_feedback(now_ms);

  if (ev == kBtnGoTriple) {
    if (mode_menu_open) {
      return;
    }
    power_menu_open = true;
    mode_menu_open = false;
    selected_power_action = kPowerShutdown;
    rover_periph.play(RoverPeriph::kMelodyMenu);
    publish_button_event(kBtnGoTriple);
    Serial.println("EVENT power menu open");
    return;
  }

  if (ev == kBtnGoLong) {
    if (power_menu_open) {
      confirm_power_action();
      return;
    }
    if (pi_session_sub_value) {
      return;
    }
    mode_menu_open = !mode_menu_open;
    power_menu_open = false;
    publish_button_event(kBtnGoLong);
    if (mode_menu_open) {
      rover_periph.play(RoverPeriph::kMelodyMenu);
      publish_drive_mode();
    } else {
      rover_periph.play(RoverPeriph::kMelodyMenuDone);
      menu_saved_flash_until = millis() + 6000;
    }
    return;
  }

  if (ev == kBtnGoShort) {
    if (power_menu_open) {
      cycle_power_action();
      rover_periph.play(RoverPeriph::kMelodyButton);
      return;
    }
    if (mode_menu_open && !pi_session_sub_value) {
      cycle_drive_mode();
      rover_periph.play(RoverPeriph::kMelodyButton);
      return;
    }
    power_menu_open = false;
    mode_menu_open = false;
    menu_saved_flash_until = 0;
    rover_periph.play(RoverPeriph::kMelodyButton);

#if defined(ROVER_SONAR)
    // Bench utility: when "ServoCal" mode is selected and we're in standby,
    // use Go short to run a local pan timing calibration instead of starting a session.
    if (!pi_session_sub_value && selected_drive_mode == kDriveServoCal) {
      run_pan_timing_cal(now_ms);
      return;
    }
#endif

    if (ros_state == RosState::kConnected) {
      button_msg.data = true;
      RCSOFTCHECK(rcl_publish(&button_pub, &button_msg, NULL));
      Serial.println("EVENT button -> /rover/button");
      for (int i = 0; i < 4; i++) {
        spin_ros_input();
      }
    }
  }
}
#endif

static void force_stop(const char *reason) {
  last_lin = 0;
  last_ang = 0;
  if (heading_lock()) {
    heading.disarm();
    heading_unlock();
  }
#if defined(ROVER_SONAR)
  sonar_drive_override = false;
  sonar_drive_lin = 0.0f;
  sonar_drive_ang = 0.0f;
  if (reason != nullptr) {
    rover_sonar.abort_escape(millis());
  }
#endif
  drv.stop();
  rover_cmd_mix_reset_trim();
  if (reason) {
    Serial.printf("DRIVE STOP: %s\n", reason);
  }
}

static uint32_t bump_event_cooldown_until = 0;

static void publish_bump_event(const char* source) {
  const uint32_t now = millis();
  if (now < bump_event_cooldown_until) {
    return;
  }
  bump_event_cooldown_until = now + BUMP_COOLDOWN_MS;
  diag_bump_count++;

  if (ros_state == RosState::kConnected) {
    bump_msg.data = true;
    RCSOFTCHECK(rcl_publish(&bump_pub, &bump_msg, NULL));
  }
#if defined(ROVER_PERIPH)
  rover_periph.notify_bump();
#endif
#ifdef ROVER_TDISPLAY_S3
  ui.bump = true;
#endif
  Serial.printf("EVENT bump — %s\n", source ? source : "?");
}

#if defined(ROVER_TDISPLAY_S3) && defined(ROVER_MCP_IR)
static void poll_mcp_ir(uint32_t now) {
  const bool session_driving =
      pi_session_sub_value && (now - last_drive_ms < 1000);
  if (!session_driving && now - last_ir_scan_ms >= 5000) {
    last_ir_scan_ms = now;
    ir_i2c_scan = scanI2cBus();
  }

  if (!mcp_ir.body_ok()) {
    if (now - last_ir_retry_ms >= 2000) {
      last_ir_retry_ms = now;
      mcp_ir.begin(MPU_SDA, MPU_SCL);
    }
  }
  {
    // Wheel ticks come from direct GPIO ISRs, not the MCP expander — publish
    // them even when the MCP IR board is missing (was gated on mcp_ir.ok()).
    static uint32_t last_tick_pub = 0;
    if (ros_state == RosState::kConnected && entities_ok &&
        (now - last_tick_pub >= 100)) {
      last_tick_pub = now;
      wheel_l_ticks_msg.data = direct_left_ticks;
      wheel_r_ticks_msg.data = direct_right_ticks;
      wheel_l_ticks_signed_msg.data = direct_left_ticks_signed;
      wheel_r_ticks_signed_msg.data = direct_right_ticks_signed;
      RCSOFTCHECK(rcl_publish(&wheel_l_ticks_pub, &wheel_l_ticks_msg, NULL));
      RCSOFTCHECK(rcl_publish(&wheel_r_ticks_pub, &wheel_r_ticks_msg, NULL));
      RCSOFTCHECK(rcl_publish(&wheel_l_ticks_signed_pub, &wheel_l_ticks_signed_msg, NULL));
      RCSOFTCHECK(rcl_publish(&wheel_r_ticks_signed_pub, &wheel_r_ticks_signed_msg, NULL));
      tick_pub_count++;
    }
  }
  if (!mcp_ir.ok()) {
    return;
  }

  const bool want_wheels =
      pi_session_sub_value || (now - last_drive_ms < 1000);
  if (want_wheels != ir_wheels_on) {
    ir_wheels_on = want_wheels;
    mcp_ir.set_wheels_enabled(want_wheels);
  }

  mcp_ir.tick(now);

  fleet_ir_service([&]() { ir_beacon.tick(); }, [&]() {
    if (!ir_beacon.in_tx_frame()) {
      fleet_ir_rx.poll(mcp_ir.tsop_active());
    }
  });

  static uint32_t last_wheel_pub = 0;
  if (ros_state == RosState::kConnected && (now - last_wheel_pub >= 100)) {
    last_wheel_pub = now;
    const bool tsop = mcp_ir.tsop_active();
    const bool peer_seen = fleet_ir_rx.detected();
    const uint8_t peer_id = peer_seen ? fleet_ir_rx.peer_id() : FLEET_IR_PEER_NONE;
    ir_detected_msg.data = tsop || peer_seen;
    ir_peer_msg.data = peer_id;
    RCSOFTCHECK(rcl_publish(&ir_detected_pub, &ir_detected_msg, NULL));
    RCSOFTCHECK(rcl_publish(&ir_peer_pub, &ir_peer_msg, NULL));

    if (fleet_ir_ping.should_ping(peer_seen, peer_id, FLEET_IR_ID, now)) {
      rover_periph.play(RoverPeriph::kMelodyFleetPing);
    }
  }
}
#endif

// micro-ROS hard limits (see metas/colcon_rover.meta): keep pub/sub counts within budget.
static bool create_entities() {
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  support_ok = true;
  RCCHECK(rclc_node_init_default(&node, "lego_rover_esp32", "", &support));
  // Drive-critical entities first: /rover/session + cmd_vel and their executor
  // handles. Any later failure still tears everything down (see kConnect).
  RCCHECK(rclc_subscription_init_best_effort(
    &session_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "rover/session"));
  RCCHECK(rclc_subscription_init_best_effort(
    &sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
  RCCHECK(rclc_executor_init(&executor, &support.context, ROVER_UROS_EXEC_HANDLES, &allocator));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &session_sub, &session_msg, &on_session, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &sub, &cmd_msg, &on_cmd, ON_NEW_DATA));
  RCCHECK(rclc_publisher_init_best_effort(
    &imu_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data"));
  RCCHECK(rclc_publisher_init_best_effort(
    &drive_diag_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
    "rover/drive_diag"));
  RCCHECK(rclc_publisher_init_default(
    &bump_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "rover/bump"));
  RCCHECK(rclc_publisher_init_default(
    &stall_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "rover/stall"));
  RCCHECK(rclc_publisher_init_default(
    &button_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "rover/button"));
  RCCHECK(rclc_publisher_init_default(
    &button_event_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
    "rover/button_event"));
  RCCHECK(rclc_publisher_init_default(
    &drive_mode_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
    "rover/drive_mode"));
  RCCHECK(rclc_publisher_init_best_effort(
    &battery_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
    "rover/battery/voltage"));
#if defined(ROVER_TDISPLAY_S3) && defined(ROVER_MCP_IR)
  RCCHECK(rclc_publisher_init_best_effort(
    &wheel_l_ticks_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32),
    "rover/wheel/left_ticks"));
  RCCHECK(rclc_publisher_init_best_effort(
    &wheel_r_ticks_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32),
    "rover/wheel/right_ticks"));
  RCCHECK(rclc_publisher_init_best_effort(
    &wheel_l_ticks_signed_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
    "rover/wheel/left_ticks_signed"));
  RCCHECK(rclc_publisher_init_best_effort(
    &wheel_r_ticks_signed_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
    "rover/wheel/right_ticks_signed"));
  RCCHECK(rclc_publisher_init_best_effort(
    &ir_detected_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
    "rover/ir/detected"));
  RCCHECK(rclc_publisher_init_best_effort(
    &ir_peer_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
    "rover/ir/peer"));
#endif
#if defined(ROVER_TDISPLAY_S3) && defined(ROVER_SONAR)
  RCCHECK(rclc_publisher_init_best_effort(
    &sonar_range_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
    "rover/sonar/range"));
  RCCHECK(rclc_publisher_init_best_effort(
    &sonar_pan_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
    "rover/sonar/pan_deg"));
  RCCHECK(rclc_publisher_init_best_effort(
    &sonar_avoid_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
    "rover/sonar/avoid_active"));
  RCCHECK(rclc_publisher_init_best_effort(
    &sonar_escape_event_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
    "rover/sonar/escape_event"));
  RCCHECK(rclc_publisher_init_best_effort(
    &sonar_escape_turn_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
    "rover/sonar/escape_turn"));
  RCCHECK(rclc_publisher_init_best_effort(
    &sonar_escape_best_deg_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
    "rover/sonar/escape_best_deg"));
  RCCHECK(rclc_publisher_init_best_effort(
    &sonar_escape_best_m_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
    "rover/sonar/escape_best_m"));
  RCCHECK(rclc_subscription_init_best_effort(
    &sonar_cal_sweep_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
    "rover/sonar/cal_sweep"));
#endif
#if defined(ROVER_VL53L)
  RCCHECK(rclc_publisher_init_best_effort(
    &tof_left_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
    "rover/tof/left"));
  RCCHECK(rclc_publisher_init_best_effort(
    &tof_right_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
    "rover/tof/right"));
#endif
#if defined(ROVER_VL53L8)
  RCCHECK(rclc_publisher_init_best_effort(
    &tof_front_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
    "rover/tof/front"));
  RCCHECK(rclc_publisher_init_best_effort(
    &tof_front_left_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
    "rover/tof/front_left"));
  RCCHECK(rclc_publisher_init_best_effort(
    &tof_front_right_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
    "rover/tof/front_right"));
  RCCHECK(rclc_publisher_init_best_effort(
    &tof_l8_cols_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "rover/tof/l8_cols"));
#endif
#ifdef ROVER_TDISPLAY_S3
  #if defined(RING_REMOTE_TOF)
  RCCHECK(rclc_subscription_init_best_effort(
    &servo_angle_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "rover/tof/status"));
#else
  RCCHECK(rclc_subscription_init_best_effort(
    &servo_angle_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
    "rover/servo/angle"));
#endif
#endif
  RCCHECK(rclc_subscription_init_best_effort(
    &heartbeat_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32),
    "rover/heartbeat"));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &heartbeat_sub, &heartbeat_msg, &on_heartbeat, ON_NEW_DATA));
#if defined(RING_REMOTE_TOF)
  ring_status_msg.data.data = ring_status_buf;
  ring_status_msg.data.size = 0;
  ring_status_msg.data.capacity = 16;  // Pro S3 b6e41ca+ sends 11 floats
  ring_l8_msg.data.data = ring_l8_buf;
  ring_l8_msg.data.size = 0;
  ring_l8_msg.data.capacity = 8;
  ring_l8_dim_buf[0].label.data = ring_l8_label_buf;
  ring_l8_dim_buf[0].label.size = 0;
  ring_l8_dim_buf[0].label.capacity = sizeof(ring_l8_label_buf);
  ring_l8_msg.layout.dim.data = ring_l8_dim_buf;
  ring_l8_msg.layout.dim.size = 0;
  ring_l8_msg.layout.dim.capacity = 1;
  ring_tl_msg.header.frame_id.data = ring_tl_frame;
  ring_tl_msg.header.frame_id.size = 0;
  ring_tl_msg.header.frame_id.capacity = sizeof(ring_tl_frame);
  ring_tr_msg.header.frame_id.data = ring_tr_frame;
  ring_tr_msg.header.frame_id.size = 0;
  ring_tr_msg.header.frame_id.capacity = sizeof(ring_tr_frame);
  RCCHECK(rclc_subscription_init_best_effort(
    &ring_l8_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "rover/tof/l8_cols"));
  RCCHECK(rclc_subscription_init_best_effort(
    &ring_tl_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "rover/tof/left"));
  RCCHECK(rclc_subscription_init_best_effort(
    &ring_tr_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "rover/tof/right"));
  RCCHECK(rclc_subscription_init_best_effort(
    &ring_rear_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "rover/tof/rear_sectors"));
  ring_rear_msg.data.data = ring_rear_buf;
  ring_rear_msg.data.size = 0;
  ring_rear_msg.data.capacity = 3;
  RCCHECK(rclc_executor_add_subscription(
    &executor, &ring_l8_sub, &ring_l8_msg, &on_ring_l8, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &ring_tl_sub, &ring_tl_msg, &on_ring_tl, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &ring_tr_sub, &ring_tr_msg, &on_ring_tr, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &ring_rear_sub, &ring_rear_msg, &on_ring_rear, ON_NEW_DATA));
#endif
#if defined(ROVER_SONAR)
  RCCHECK(rclc_executor_add_subscription(
    &executor, &sonar_cal_sweep_sub, &sonar_cal_sweep_msg, &on_sonar_cal_sweep,
    ON_NEW_DATA));
#endif
#ifdef ROVER_TDISPLAY_S3
  RCCHECK(rclc_executor_add_subscription(
#if defined(RING_REMOTE_TOF)
    &executor, &servo_angle_sub, &ring_status_msg, &on_servo_angle, ON_NEW_DATA));
#else
    &executor, &servo_angle_sub, &servo_angle_msg, &on_servo_angle, ON_NEW_DATA));
#endif
#endif
  RCCHECK(rclc_subscription_init_default(
    &speaker_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32), "rover/speaker/code"));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &speaker_sub, &speaker_msg, &on_speaker, ON_NEW_DATA));
  bump_msg.data = false;
  stall_msg.data = false;
  button_msg.data = false;
  button_event_msg.data = 0;
  drive_mode_msg.data = static_cast<uint8_t>(kDriveExplore);
  battery_msg.data = 0.0f;
  wheel_l_ticks_msg.data = 0;
  wheel_r_ticks_msg.data = 0;
  servo_angle_msg.data = 90.0f;
#if defined(ROVER_SONAR)
  sonar_range_msg.range = std::numeric_limits<float>::quiet_NaN();
  sonar_range_msg.min_range = 0.02f;
  sonar_range_msg.max_range = 4.0f;
  sonar_range_msg.field_of_view = 0.26f;
  sonar_range_msg.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;
  sonar_pan_msg.data = static_cast<float>(SONAR_PAN_CENTER_DEG);
  sonar_avoid_msg.data = false;
  sonar_escape_event_msg.data = 0;
  sonar_escape_turn_msg.data = 0.0f;
  sonar_escape_best_deg_msg.data = static_cast<float>(SONAR_PAN_CENTER_DEG);
  sonar_escape_best_m_msg.data = 0.0f;
#endif
#if defined(ROVER_VL53L)
  tof_left_msg.range = std::numeric_limits<float>::quiet_NaN();
  tof_left_msg.min_range = 0.02f;
  tof_left_msg.max_range = 1.3f;
  tof_left_msg.field_of_view = 0.47f;
  tof_left_msg.radiation_type = sensor_msgs__msg__Range__INFRARED;
  tof_right_msg = tof_left_msg;
#endif
#if defined(ROVER_VL53L8)
  tof_front_msg.range = std::numeric_limits<float>::quiet_NaN();
  tof_front_msg.min_range = 0.02f;
  tof_front_msg.max_range = 4.0f;
  tof_front_msg.field_of_view = 0.80f;
  tof_front_msg.radiation_type = sensor_msgs__msg__Range__INFRARED;
  tof_front_left_msg = tof_front_msg;
  tof_front_right_msg = tof_front_msg;
  tof_l8_cols_msg.layout.dim.data = nullptr;
  tof_l8_cols_msg.layout.dim.size = 0;
  tof_l8_cols_msg.layout.dim.capacity = 0;
  tof_l8_cols_msg.layout.data_offset = 0;
  tof_l8_cols_msg.data.data = tof_l8_cols_data;
  tof_l8_cols_msg.data.size = 8;
  tof_l8_cols_msg.data.capacity = 8;
  for (uint8_t i = 0; i < 8; i++) {
    tof_l8_cols_data[i] = std::numeric_limits<float>::quiet_NaN();
  }
#endif
  session_msg.data = false;
  pi_session_sub_value = false;
  return true;
}

// Teardown must never skip a fini: a skipped fini leaks an rmw pool slot and the
// next create_entities fails (fail=N@heartbeat/speaker). Call directly; the
// caller already holds uros_mu (recursive) or entities_ok=false has fenced off
// the other tasks.
#define UROS_FINI(fn) \
  { \
    rcl_ret_t rc = fn; \
    (void)rc; \
  }
static void destroy_entities() {
  // Previously returned when !entities_ok, which leaked the session/node after a
  // partial create_entities failure and wedged every later reconnect.
  if (!entities_ok && !support_ok) return;
  // Serialize against imu_diag_task rcl_publish / main spin. Wait long enough to
  // outlast a reliable publish: if this lock fails, every RCSOFTCHECK below can
  // also miss its 40 ms lock and skip the fini, leaking rmw pool slots so the next
  // create_entities fails on the last subscription (drive_diag fail=N@speaker_sub).
  const bool destroy_locked = uros_lock(pdMS_TO_TICKS(1500));
  entities_ok = false;

  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  UROS_FINI(rcl_subscription_fini(&sub, &node));
  UROS_FINI(rcl_subscription_fini(&session_sub, &node));
  UROS_FINI(rcl_subscription_fini(&speaker_sub, &node));
  UROS_FINI(rcl_subscription_fini(&heartbeat_sub, &node));
#if defined(RING_REMOTE_TOF)
  UROS_FINI(rcl_subscription_fini(&ring_l8_sub, &node));
  UROS_FINI(rcl_subscription_fini(&ring_tl_sub, &node));
  UROS_FINI(rcl_subscription_fini(&ring_tr_sub, &node));
#endif
  UROS_FINI(rcl_publisher_fini(&imu_pub, &node));
  UROS_FINI(rcl_publisher_fini(&drive_diag_pub, &node));
  UROS_FINI(rcl_publisher_fini(&bump_pub, &node));
  UROS_FINI(rcl_publisher_fini(&stall_pub, &node));
  UROS_FINI(rcl_publisher_fini(&button_pub, &node));
  UROS_FINI(rcl_publisher_fini(&button_event_pub, &node));
  UROS_FINI(rcl_publisher_fini(&drive_mode_pub, &node));
  UROS_FINI(rcl_publisher_fini(&battery_pub, &node));
#if defined(ROVER_TDISPLAY_S3) && defined(ROVER_MCP_IR)
  UROS_FINI(rcl_publisher_fini(&wheel_l_ticks_pub, &node));
  UROS_FINI(rcl_publisher_fini(&wheel_r_ticks_pub, &node));
  UROS_FINI(rcl_publisher_fini(&wheel_l_ticks_signed_pub, &node));
  UROS_FINI(rcl_publisher_fini(&wheel_r_ticks_signed_pub, &node));
#endif
#if defined(ROVER_TDISPLAY_S3) && defined(ROVER_SONAR)
  UROS_FINI(rcl_publisher_fini(&sonar_range_pub, &node));
  UROS_FINI(rcl_publisher_fini(&sonar_pan_pub, &node));
  UROS_FINI(rcl_publisher_fini(&sonar_avoid_pub, &node));
  UROS_FINI(rcl_publisher_fini(&sonar_escape_event_pub, &node));
  UROS_FINI(rcl_publisher_fini(&sonar_escape_turn_pub, &node));
  UROS_FINI(rcl_publisher_fini(&sonar_escape_best_deg_pub, &node));
  UROS_FINI(rcl_publisher_fini(&sonar_escape_best_m_pub, &node));
  UROS_FINI(rcl_subscription_fini(&sonar_cal_sweep_sub, &node));
#endif
#if defined(ROVER_VL53L)
  UROS_FINI(rcl_publisher_fini(&tof_left_pub, &node));
  UROS_FINI(rcl_publisher_fini(&tof_right_pub, &node));
#endif
#if defined(ROVER_VL53L8)
  UROS_FINI(rcl_publisher_fini(&tof_front_pub, &node));
  UROS_FINI(rcl_publisher_fini(&tof_front_left_pub, &node));
  UROS_FINI(rcl_publisher_fini(&tof_front_right_pub, &node));
  UROS_FINI(rcl_publisher_fini(&tof_l8_cols_pub, &node));
#endif
#ifdef ROVER_TDISPLAY_S3
  UROS_FINI(rcl_subscription_fini(&servo_angle_sub, &node));
#endif
  rclc_executor_fini(&executor);
  UROS_FINI(rcl_node_fini(&node));
  rclc_support_fini(&support);
  entities_ok = false;
  support_ok = false;
  if (destroy_locked) uros_unlock();
}

static void on_session_lost() {
  force_stop("agent lost");
  ros_state = RosState::kWaitAgent;
  ros_connected_at_ms = 0;
  // Drop Connected before fini so imu_diag_task skips rcl_publish.
  destroy_entities();
  Serial.println("micro-ROS agent lost — waiting to reconnect...");
}

#if defined(ROVER_MICROROS_WIFI) && defined(ENABLE_PS4_ESPNOW)
static void rover_store_cmd_twist(float lin, float ang, uint32_t ms) {
  portENTER_CRITICAL(&cmd_twist_mux);
  last_lin = lin;
  last_ang = ang;
  last_drive_ms = ms;
  portEXIT_CRITICAL(&cmd_twist_mux);
}

static void rover_clear_cmd_twist() {
  portENTER_CRITICAL(&cmd_twist_mux);
  last_lin = 0.0f;
  last_ang = 0.0f;
  last_drive_ms = 0;
  portEXIT_CRITICAL(&cmd_twist_mux);
}

static void rover_read_cmd_twist(float* lin, float* ang, uint32_t* ms) {
  portENTER_CRITICAL(&cmd_twist_mux);
  if (lin) {
    *lin = last_lin;
  }
  if (ang) {
    *ang = last_ang;
  }
  if (ms) {
    *ms = last_drive_ms;
  }
  portEXIT_CRITICAL(&cmd_twist_mux);
}

static void ps4_drive_fn(float linear_x, float angular_z, RoverPs4CmdKind kind) {
  if (drive_blocked()) {
    drv.set_target(0.0f, 0.0f);
    return;
  }
  if (kind == kPs4CmdFailsafe) {
    rover_clear_cmd_twist();
    if (heading_lock()) {
      heading.disarm();
      heading_unlock();
    }
    rover_cmd_mix_reset_trim();
    drv.set_target(0.0f, 0.0f);
    return;
  }
  if (kind == kPs4CmdZero) {
    rover_store_cmd_twist(0.0f, 0.0f, millis());
    float l = 0.0f;
    float r = 0.0f;
    rover_cmd_mix_twist(0.0f, 0.0f, last_yaw_rate, 0.01f, false, &l, &r);
    drv.set_target(l, r);
    return;
  }
  if (kind == kPs4CmdTwist) {
    rover_store_cmd_twist(linear_x, angular_z, millis());
    float l = 0.0f;
    float r = 0.0f;
    rover_cmd_mix_twist(linear_x, angular_z, last_yaw_rate, 0.01f, false, &l, &r);
    drv.set_target(l, r);
  }
}
#endif

static void apply_drive(float yaw_rate, float dt) {
  if (drive_blocked()) {
    force_stop(nullptr);
    return;
  }

  constexpr uint32_t CMD_TIMEOUT_MS = 400;
  uint32_t cmd_ms = 0;
  float v = 0.0f;
  float turn = 0.0f;
  bool ps4_cmd_active = false;
#if defined(ROVER_MICROROS_WIFI) && defined(ENABLE_PS4_ESPNOW)
  const RoverPs4DriveOut ps4 = rover_ps4_espnow_poll(millis());
  if (ps4.failsafe) {
    if (heading_lock()) {
      heading.disarm();
      heading_unlock();
    }
  } else {
    ps4_cmd_active = ps4.override_ros;
  }
  if (ps4_cmd_active) {
    return;
  }
  rover_read_cmd_twist(&v, &turn, &cmd_ms);
#else
  cmd_ms = last_drive_ms;
  v = last_lin;
  turn = last_ang;
#endif
  const bool cmd_fresh = cmd_ms != 0 && (millis() - cmd_ms) <= CMD_TIMEOUT_MS;

#if defined(ROVER_SONAR)
  if (!sonar_drive_override && (!cmd_fresh || (!pi_session_sub_value && !ps4_cmd_active))) {
#else
  if (!cmd_fresh || (!pi_session_sub_value && !ps4_cmd_active)) {
#endif
    drv.set_target(0.0f, 0.0f);
    return;
  }

#if defined(ROVER_SONAR)
  if (sonar_scan_hold()) {
    drv.set_target(0.0f, 0.0f);
    return;
  }
  if (sonar_drive_override) {
    v = sonar_drive_lin;
    turn = sonar_drive_ang;
  }
#endif
#if defined(ROVER_SONAR)
  const bool sonar_override = sonar_drive_override;
#else
  const bool sonar_override = false;
#endif

  float l = 0.0f;
  float r = 0.0f;
  rover_cmd_mix_twist(v, turn, yaw_rate, dt, sonar_override, &l, &r);
  last_heading_trim = rover_cmd_mix_trim_out();
  drv.set_target(l, r);
}

static void ingest_cmd_vel_twist(float lin, float ang, bool from_ps4) {
  if (drive_blocked()) {
    if (!from_ps4) {
      diag_cmd_drop++;
    }
    return;
  }
  if (!from_ps4 && !pi_session_sub_value) {
    diag_cmd_drop++;
    return;
  }
#if defined(ROVER_MICROROS_WIFI) && defined(ENABLE_PS4_ESPNOW)
  rover_store_cmd_twist(lin, ang, millis());
#else
  last_lin = lin;
  last_ang = ang;
  last_drive_ms = millis();
#endif
  if (!from_ps4) {
    last_pi_traffic_ms = millis();
    bridge_live_latched = true;
  }
}

void on_cmd(const void *msgin) {
  diag_cmd_count++;
  const auto *msg = (const geometry_msgs__msg__Twist *)msgin;
#ifndef CMD_VEL_CROSS_FIX
#define CMD_VEL_CROSS_FIX 0
#endif
#if CMD_VEL_CROSS_FIX
  ingest_cmd_vel_twist(static_cast<float>(msg->angular.z), static_cast<float>(msg->linear.x), false);
#else
  ingest_cmd_vel_twist(static_cast<float>(msg->linear.x), static_cast<float>(msg->angular.z), false);
#endif
}

static void handle_ros_state() {
  const uint32_t now = millis();
#if defined(ROVER_MICROROS_WIFI)
  {
    // Wi-Fi re-joined after a loss: rebuild the XRCE session + UDP transport from scratch rather
    // than waiting for ping misses on a session the agent may already have reaped.
    static uint32_t seen_epoch = 0;
    const uint32_t ep = rover_wifi_link_epoch();
    if (ep != seen_epoch) {
      seen_epoch = ep;
      if (ros_state == RosState::kConnected || ros_state == RosState::kConnect) {
        Serial.printf("[diag %lu] Wi-Fi re-joined (epoch %lu): micro-ROS session re-init\n",
                      (unsigned long)now, (unsigned long)ep);
        ros_state = RosState::kDisconnect;
      }
    }
    if (!rover_wifi_link_up() && ros_state == RosState::kWaitAgent) {
      return;   // no point pinging the agent with no association
    }
  }
#endif
  switch (ros_state) {
  case RosState::kWaitAgent:
    if (now - last_uros_ping_ms < 400) {
      break;
    }
    last_uros_ping_ms = now;
    if (!uros_lock(pdMS_TO_TICKS(ROVER_UROS_PING_LOCK_MS))) {
      break;
    }
    {
      const bool found = (RMW_RET_OK == rmw_uros_ping_agent(100, 1));
      uros_unlock();
      if (found) {
        Serial.println("micro-ROS agent found — connecting...");
        ros_state = RosState::kConnect;
      }
    }
    break;

  case RosState::kConnect: {
    const bool create_locked = uros_lock(pdMS_TO_TICKS(1500));
    const bool created = create_entities();
    if (!created) {
      // Never leave a half-alive session: full teardown, then re-handshake.
      destroy_entities();
    }
    if (create_locked) uros_unlock();
    if (created) {
      entities_ok = true;
      ros_state = RosState::kConnected;
      ros_connected_at_ms = millis();
      uros_ping_miss = 0;
      uros_ping_fail_streak = 0;
      uros_diag_up++;
      Serial.printf("[diag %lu] UROS_UP #%lu micro-ROS ready mpu=%d\n",
                    (unsigned long)millis(), (unsigned long)uros_diag_up, (int)mpu.ok());
#if defined(ROVER_PERIPH)
      if (!periph_ready_played) {
        periph_ready_played = true;
        rover_periph.notify_ready();
        rover_boot_beep_note_agent();
      }
#endif
#if defined(ROVER_VL53L)
      rover_diag_event("vl53_link L=%s R=%s", side_tof.left_ok() ? "OK" : "--",
                       side_tof.right_ok() ? "OK" : "--");
#endif
#ifdef ROVER_TDISPLAY_S3
      publish_drive_mode();
#endif
    } else {
      uros_diag_fail++;
      Serial.printf("[diag %lu] UROS_CREATE_FAIL #%lu line=%d rc=%d — retrying\n",
                    (unsigned long)millis(), (unsigned long)uros_diag_fail,
                    uros_diag_fail_line, uros_diag_fail_rc);
      ros_state = RosState::kWaitAgent;
    }
    break;
  }

  case RosState::kConnected:
    if (now - last_uros_ping_ms < ROVER_UROS_PING_PERIOD_MS) {
      break;
    }
    last_uros_ping_ms = now;
    // Pinging outside uros_mu raced imu_diag_task (core 1, prio 3), whose reliable
    // rcl_publish runs the same XRCE session: shared custom-transport rx buffer,
    // on_pong_flag reset after send, concurrent output-stream flush. Pongs were
    // lost/clobbered, 6 "misses" tore down a healthy session (agent log: closed +
    // established every few seconds while ICMP ping stayed at 0% loss).
    if (!uros_lock(pdMS_TO_TICKS(ROVER_UROS_PING_LOCK_MS))) {
      break;  // session busy = in use; not evidence of a dead agent
    }
    {
      const bool pong = (RMW_RET_OK == rmw_uros_ping_agent(ROVER_UROS_PING_MS, 1));
      uros_unlock();
      const uint32_t t = millis();
      const bool rx_recent =
          last_pi_traffic_ms != 0 && (t - last_pi_traffic_ms) < ROVER_UROS_RX_LIVE_MS;
#if defined(ROVER_MICROROS_WIFI)
      rover_wifi_link_quality(pong);   // agent ping = link-health sample for link-quality roaming
#endif
      if (pong) {
        uros_ping_miss = 0;
        uros_ping_fail_streak = 0;
        break;
      }
      uros_diag_miss_total++;
      if (uros_ping_fail_streak < 0xFFFF) uros_ping_fail_streak++;
      if (!rx_recent) {
        uros_ping_miss++;
      }
      if (uros_ping_miss >= ROVER_UROS_PING_MISS ||
          uros_ping_fail_streak >= ROVER_UROS_PING_FAIL_HARD) {
        uros_diag_lost++;
        Serial.printf("[diag %lu] UROS_LOST #%lu after %u misses (streak %u, rx_age=%ld) rssi=%d\n",
                      (unsigned long)t, (unsigned long)uros_diag_lost,
                      (unsigned)uros_ping_miss, (unsigned)uros_ping_fail_streak,
                      last_pi_traffic_ms ? (long)(t - last_pi_traffic_ms) : -1L, WiFi.RSSI());
        uros_ping_miss = 0;
        uros_ping_fail_streak = 0;
#if defined(ROVER_MICROROS_WIFI)
        rover_wifi_link_quality(false);   // session lost on an associated link
#endif
        ros_state = RosState::kDisconnect;
      }
    }
    break;

  case RosState::kDisconnect:
    on_session_lost();
    break;
  }
}

static int link_state_code() {
  switch (ros_state) {
    case RosState::kConnect:
      return 1;
    case RosState::kConnected:
      return 2;
    case RosState::kDisconnect:
      return 3;
    default:
      return 0;
  }
}

static void update_status_led(uint32_t now_ms) {
  constexpr uint32_t CMD_TIMEOUT_MS = 400;
  const bool cmd_fresh = (now_ms - last_drive_ms) <= CMD_TIMEOUT_MS;
  const bool moving =
      cmd_fresh && (fabsf(last_lin) > 0.03f || fabsf(last_ang) > 0.03f);

#if defined(ROVER_PERIPH)
  if (!mpu.ok() && rover_boot_beep_local_grace_over(now_ms)) {
    status_led.set_state(LedState::kMpuError);
    status_led.tick(now_ms);
    return;
  }
#endif

  switch (ros_state) {
    case RosState::kWaitAgent:
      status_led.set_state(LedState::kWaitAgent);
      break;
    case RosState::kConnect:
      status_led.set_state(LedState::kConnecting);
      break;
    case RosState::kConnected:
      status_led.set_state(moving ? LedState::kDriving : LedState::kReady);
      break;
    case RosState::kDisconnect:
      status_led.set_state(LedState::kLinkLost);
      break;
  }
  status_led.tick(now_ms);
}

static void calibrate_gyro() {
  if (!mpu.ok()) return;
  Serial.println("MPU gyro cal — hold rover still...");
  heading.begin();
  float sum_ax = 0, sum_ay = 0, sum_az = 0;
  int n = 0;
  uint32_t prev_ms = millis();
  const uint32_t t0 = prev_ms;
  while (millis() - t0 < 2800) {
    float ax, ay, az, gx, gy, gz;
    const uint32_t now = millis();
    float dt = (now - prev_ms) / 1000.0f;
    prev_ms = now;
    if (dt < 0.001f) {
      dt = 0.001f;
    }
    if (mpu.read(ax, ay, az, gx, gy, gz)) {
      heading.update(imu_yaw_rate(gx, gy, gz), dt, true);
      sum_ax += ax;
      sum_ay += ay;
      sum_az += az;
      n++;
    }
    status_led.tick(now);
    delay(5);
  }
  if (n > 0) {
    Serial.printf("Gyro bias=%.4f rad/s ready=%d\n", heading.bias_rad_s(),
                  heading.ready() ? 1 : 0);
    Serial.printf("MPU at rest: ax=%.2f ay=%.2f az=%.2f g  ", sum_ax / n, sum_ay / n,
                  sum_az / n);
    Serial.println("(flat + Z-up: |az|~1g; spin CW from above: yaw rate should go negative)");
    rover_diag_event("imu_cal bias=%.4f ready=%d", heading.bias_rad_s(), heading.ready() ? 1 : 0);
  }
}

static bool imu_stationary() {
  constexpr uint32_t CMD_IDLE_MS = 400;
  if (millis() - last_drive_ms < CMD_IDLE_MS) {
    return false;
  }
  if (fabsf(drv.cur_left()) > 0.04f || fabsf(drv.cur_right()) > 0.04f) {
    return false;
  }
  if (fabsf(drv.tgt_left()) > 0.04f || fabsf(drv.tgt_right()) > 0.04f) {
    return false;
  }
  return true;
}

#ifndef ROVER_DIAG_PERIOD_MS
#define ROVER_DIAG_PERIOD_MS 100
#endif

// FreeRTOS IMU sample + /imu/data publish + DIAG tick (25 ms task period).
// Main loop is too slow for steady sensor rates; this task owns IMU publish.
static void imu_diag_task(void *param) {
  (void)param;
  static uint32_t last_imu_pub = 0;
  static uint32_t last_diag_ms = 0;
  static uint32_t prev_sample_ms = 0;
  static bool imu_frame_ready = false;
  TickType_t wake = xTaskGetTickCount();

  constexpr uint32_t IMU_TICK_MS = 25;
  constexpr uint32_t IMU_PUB_PERIOD_MS = IMU_TICK_MS;

  for (;;) {
    const uint32_t now = millis();

    float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    const bool imu_ok = mpu.ok() && mpu.read(ax, ay, az, gx, gy, gz);
    float yaw_rate = 0.0f;
    if (imu_ok) {
      yaw_rate = imu_yaw_rate(gx, gy, gz);
      float dt = 0.05f;
      if (prev_sample_ms != 0) {
        dt = (now - prev_sample_ms) / 1000.0f;
        if (dt < 0.001f) dt = 0.001f;
        if (dt > 0.05f) dt = 0.05f;
      }
      prev_sample_ms = now;
      if (heading_lock()) {
        heading.update(yaw_rate, dt, imu_stationary());
        last_imu_yaw_deg = heading.angle_deg_wrapped();
        last_imu_gz_dps = heading.rate_dps();
        const float rate_z = heading.rate_rad_s();
        const bool ready = heading.ready();
        const float bias = heading.bias_rad_s();
        heading_unlock();
        last_imu_ax = ax;
        last_imu_ay = ay;
        last_imu_az_g = az;
        last_imu_gx = gx;
        last_imu_gy = gy;
        last_imu_gz = gz;
        last_yaw_rate = yaw_rate;
        last_imu_ok = true;
        if (!imu_rest_logged && ready && imu_stationary()) {
          imu_rest_logged = true;
          rover_diag_event("mpu_rest ax=%.2f ay=%.2f az=%.2f bias=%.4f gz=%.2f", ax, ay, az,
                           bias, last_imu_gz_dps);
        }
        (void)rate_z;
      }
    } else {
      last_imu_ok = false;
    }

#ifdef ROVER_TDISPLAY_S3
    const bool imu_clear = now >= button_priority_until;
#else
    const bool imu_clear = true;
#endif

    if (imu_ok && imu_clear && (now - last_imu_pub >= IMU_PUB_PERIOD_MS)) {
      if (!imu_frame_ready) {
        static char imu_frame_id[] = "imu_link";
        imu_msg.header.frame_id.data = imu_frame_id;
        imu_msg.header.frame_id.size = sizeof(imu_frame_id) - 1;
        imu_msg.header.frame_id.capacity = sizeof(imu_frame_id);
        for (int i = 0; i < 9; ++i) {
          imu_msg.orientation_covariance[i] = 0.0;
          imu_msg.angular_velocity_covariance[i] = 0.0;
          imu_msg.linear_acceleration_covariance[i] = 0.0;
        }
        imu_msg.orientation_covariance[0] = 1.0e3;
        imu_msg.orientation_covariance[4] = 1.0e3;
        imu_msg.orientation_covariance[8] = 0.05;
        imu_msg.angular_velocity_covariance[0] = 0.02;
        imu_msg.angular_velocity_covariance[4] = 0.02;
        imu_msg.angular_velocity_covariance[8] = 0.02;
        imu_frame_ready = true;
      }
      imu_msg.header.stamp.sec = static_cast<int32_t>(now / 1000);
      imu_msg.header.stamp.nanosec = static_cast<uint32_t>((now % 1000) * 1000000UL);
      imu_msg.linear_acceleration.x = ax * 9.80665f;
      imu_msg.linear_acceleration.y = ay * 9.80665f;
      imu_msg.linear_acceleration.z = az * 9.80665f;
      imu_msg.angular_velocity.x = gx;
      imu_msg.angular_velocity.y = gy;
      float rate_rad_s = 0.0f;
      float yaw_for_quat = last_imu_yaw_deg;
      if (heading_lock()) {
        rate_rad_s = heading.rate_rad_s();
        yaw_for_quat = heading.angle_deg_wrapped();
        heading_unlock();
      }
      imu_msg.angular_velocity.z = rate_rad_s;
      {
        const float yaw_rad = yaw_for_quat * 0.017453292519943295f;
        const float half = 0.5f * yaw_rad;
        imu_msg.orientation.x = 0.0;
        imu_msg.orientation.y = 0.0;
        imu_msg.orientation.z = sinf(half);
        imu_msg.orientation.w = cosf(half);
      }

      bool do_motion = false;
      bool imu_sent = false;
      // Brief uros_mu wait; best-effort publish must not block on reliable ACKs.
      // Only advance last_imu_pub after a successful publish (or when unconnected).
      if (uros_lock(pdMS_TO_TICKS(20))) {
        if (ros_state == RosState::kConnected && entities_ok) {
          rcl_ret_t imu_rc = rcl_publish(&imu_pub, &imu_msg, NULL);
          imu_sent = (imu_rc == RCL_RET_OK);
          last_imu_pub = now;
          do_motion = true;
        } else {
          last_imu_pub = now;  // avoid spin while linking
        }
        uros_unlock();
      }
#if defined(ROVER_MICROROS_WIFI)
      {
        // Publish stall >= 1 s on a live session (send failing or session lock held) = one bad
        // link-health sample per stall, reported when it ends or every second while it lasts.
        static uint32_t imu_ok_ms = 0, imu_gap_noted_ms = 0;
        if (ros_state == RosState::kConnected && entities_ok) {
          if (imu_sent || !imu_ok_ms) {
            imu_ok_ms = now;
            imu_gap_noted_ms = 0;
          } else if (now - imu_ok_ms >= 1000U && (!imu_gap_noted_ms || now - imu_gap_noted_ms >= 1000U)) {
            imu_gap_noted_ms = now;
            rover_wifi_link_gap(now - imu_ok_ms);
          }
        } else {
          imu_ok_ms = 0;
        }
      }
#endif
      if (do_motion) {
        const float motor_l = fmaxf(fabsf(drv.tgt_left()), fabsf(drv.cur_left()));
        const float motor_r = fmaxf(fabsf(drv.tgt_right()), fabsf(drv.cur_right()));
#if defined(ROVER_TDISPLAY_S3) && defined(ROVER_MCP_IR)
        // Wheel ticks come from direct GPIO ISRs; Rover has no MCP expander, so
        // mcp_ir ticks were always 0 and stall detect fired on every cruise.
        const uint32_t wl = mcp_ir.ok() ? mcp_ir.wheel_left_ticks() : direct_left_ticks;
        const uint32_t wr = mcp_ir.ok() ? mcp_ir.wheel_right_ticks() : direct_right_ticks;
#else
        const uint32_t wl = 0;
        const uint32_t wr = 0;
#endif
        motion.update(ax, ay, az, gx, gy, gz, motor_l, motor_r, wl, wr, now);
        if (motion.bump()) {
          imu_bump_pending = true;
        }
        if (motion.stall()) {
          imu_stall_pending = true;
        }
        motion.clear_events();
      }
    }


#if defined(ROVER_SONAR) || defined(ROVER_VL53L)
    // Snapshot only — Serial/UDP DIAG emit runs in loop() (was blocking this task ~30ms+).
    if (now - last_diag_ms >= ROVER_DIAG_PERIOD_MS && !imu_diag_line_pending) {
      last_diag_ms = now;
      RoverDiagSample diag{};
      diag.now_ms = now;
      diag.link_state = link_state_code();
#ifdef ROVER_TDISPLAY_S3
      diag.session = pi_session_sub_value;
#else
      diag.session = false;
#endif
#if defined(ROVER_SONAR)
      diag.cal_active = rover_sonar.cal_sweep_active();
      diag.cal_step = rover_sonar.cal_step();
      diag.cal_snaps = rover_sonar.cal_snap_count();
      diag.pan_deg = rover_sonar.pan_deg();
      diag.range_m = rover_sonar.range_m();
#else
      diag.cal_active = false;
      diag.pan_deg = 90.0f;
      diag.range_m = -1.0f;
#endif
      diag.cmd_lin = last_lin;
      diag.cmd_ang = last_ang;
      diag.motor_l = drv.cur_left();
      diag.motor_r = drv.cur_right();
#ifdef ROVER_TDISPLAY_S3
      diag.bat_v = battery.voltage();
#else
      diag.bat_v = 0.0f;
#endif
      diag.yaw_deg = last_imu_yaw_deg;
      diag.gz_dps = last_imu_gz_dps;
      diag.htrim = last_heading_trim;
      diag.az_g = last_imu_az_g;
#if defined(ROVER_VL53L)
      diag.tof_l_m = side_tof.left_ok() ? side_tof.range_left_m() : -1.0f;
      diag.tof_r_m = side_tof.right_ok() ? side_tof.range_right_m() : -1.0f;
#endif
      // pan_stk field: reuse to report imu_diag free stack words (was pan-only).
      if (imu_diag_task_handle != nullptr) {
        diag.pan_stack_words = uxTaskGetStackHighWaterMark(imu_diag_task_handle);
      }
      imu_diag_line_sample = diag;
      imu_diag_line_pending = true;
    }
#endif

    // One publish per 25 ms tick → ~40 Hz /imu/data (matches task cadence).
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(IMU_TICK_MS));
  }
}

#ifndef ROVER_TOF_PUB_PERIOD_MS
#define ROVER_TOF_PUB_PERIOD_MS 100
#endif
#ifndef ROVER_L8_PUB_PERIOD_MS
// ~38 ms Wire hold per dump @400 kHz; at 200 ms that cost ~15 Hz IMU (measured).
// 500 ms (~2 Hz) leaves enough bus for IMU ≥18 Hz while front ToF still usable.
#define ROVER_L8_PUB_PERIOD_MS 1500
#endif
#ifndef ROVER_L8_POLL_PERIOD_MS
#define ROVER_L8_POLL_PERIOD_MS 1500
#endif

// Poll + publish ToF on its own task (pre-rate-task this was loop-gated and
// raced with imu_diag for uros_mu). I2C stays behind RoverI2cGuard in drivers.
static void tof_pub_task(void *param) {
  (void)param;
  static uint32_t last_tof_pub = 0;
  static uint32_t last_l8_pub = 0;
  static uint32_t last_l8_poll = 0;
  static uint8_t phase = 0;
  for (;;) {
    const uint32_t now0 = millis();
    // Stagger side vs L8 so one task iteration never stacks both I2C bursts.
#if defined(ROVER_VL53L)
    if ((phase & 1u) == 0u && side_tof.ok()) {
      side_tof.poll();
    }
#endif
#if defined(ROVER_VL53L8)
    if ((phase & 1u) == 1u && front_tof.ok() &&
        (now0 - last_l8_poll >= ROVER_L8_POLL_PERIOD_MS)) {
      last_l8_poll = now0;
      front_tof.poll();
    }
#endif
    phase++;

    const uint32_t now = millis();
    if (ros_state == RosState::kConnected && entities_ok) {
#if defined(ROVER_VL53L)
      if (side_tof.ok() && (now - last_tof_pub >= ROVER_TOF_PUB_PERIOD_MS)) {
        const int32_t sec = static_cast<int32_t>(now / 1000);
        const uint32_t nsec = static_cast<uint32_t>((now % 1000) * 1000000UL);
        bool okL = side_tof.left_ok();
        bool okR = side_tof.right_ok();
        float mL = okL ? side_tof.range_left_m() : -1.0f;
        float mR = okR ? side_tof.range_right_m() : -1.0f;
#if defined(ROVER_SONAR)
        rover_sonar.set_side_hint(okL ? mL : -1.0f, okR ? mR : -1.0f);
#endif
#if ROVER_VL53_SWAP_LR
        const bool t_ok = okL;
        okL = okR;
        okR = t_ok;
        const float t_m = mL;
        mL = mR;
        mR = t_m;
#endif
        if (uros_lock()) {
          if (ros_state == RosState::kConnected && entities_ok) {
            if (okL) {
              tof_left_msg.range =
                  (mL > 0.0f) ? mL : std::numeric_limits<float>::quiet_NaN();
              tof_left_msg.header.stamp.sec = sec;
              tof_left_msg.header.stamp.nanosec = nsec;
              (void)rcl_publish(&tof_left_pub, &tof_left_msg, NULL);
            }
            if (okR) {
              tof_right_msg.range =
                  (mR > 0.0f) ? mR : std::numeric_limits<float>::quiet_NaN();
              tof_right_msg.header.stamp.sec = sec;
              tof_right_msg.header.stamp.nanosec = nsec;
              (void)rcl_publish(&tof_right_pub, &tof_right_msg, NULL);
            }
            last_tof_pub = now;
          }
          uros_unlock();
        }
      }
#endif
#if defined(ROVER_VL53L8)
      if (front_tof.ok() && (now - last_l8_pub >= ROVER_L8_PUB_PERIOD_MS)) {
        const int32_t sec = static_cast<int32_t>(now / 1000);
        const uint32_t nsec = static_cast<uint32_t>((now % 1000) * 1000000UL);
        const float fc = front_tof.range_center_m();
        const float fl = front_tof.range_left_m();
        const float fr = front_tof.range_right_m();
        for (uint8_t i = 0; i < 8; i++) {
          const float c = front_tof.column_m(i);
          tof_l8_cols_data[i] =
              (c > 0.0f) ? c : std::numeric_limits<float>::quiet_NaN();
        }
        bool published = false;
        if (uros_lock()) {
          if (ros_state == RosState::kConnected && entities_ok) {
            tof_front_msg.range =
                (fc > 0.0f) ? fc : std::numeric_limits<float>::quiet_NaN();
            tof_front_msg.header.stamp.sec = sec;
            tof_front_msg.header.stamp.nanosec = nsec;
            (void)rcl_publish(&tof_front_pub, &tof_front_msg, NULL);
            tof_front_left_msg.range =
                (fl > 0.0f) ? fl : std::numeric_limits<float>::quiet_NaN();
            tof_front_left_msg.header.stamp.sec = sec;
            tof_front_left_msg.header.stamp.nanosec = nsec;
            (void)rcl_publish(&tof_front_left_pub, &tof_front_left_msg, NULL);
            tof_front_right_msg.range =
                (fr > 0.0f) ? fr : std::numeric_limits<float>::quiet_NaN();
            tof_front_right_msg.header.stamp.sec = sec;
            tof_front_right_msg.header.stamp.nanosec = nsec;
            (void)rcl_publish(&tof_front_right_pub, &tof_front_right_msg, NULL);
            (void)rcl_publish(&tof_l8_cols_pub, &tof_l8_cols_msg, NULL);
            last_l8_pub = now;
            published = true;
          }
          uros_unlock();
        }
#if defined(ROVER_PERIPH)
        if (published) {
          for (uint8_t i = 0; i < 8; i++) {
            l8_cols_pending_data[i] = tof_l8_cols_data[i];
          }
          l8_cols_pending_ms = now;
          l8_cols_pending = true;  // drain in loop() — keep tof stack thin
        }
#endif
      }
#endif
    }
    // 50 ms tick: alternate phases => side poll ~10 Hz, L8 poll ~5 Hz.
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void setup() {
  rover_board_power_on();
  SmoothDrive::gpio_safe_idle(DIR_L, PWM_L, DIR_R, PWM_R);
#if defined(ROVER_PERIPH)
  rover_periph.begin_speaker(PIN_ROVER_SPEAKER);
  rover_boot_beep_start();
#endif

  Serial.begin(115200);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
  delay(500);
  if (uros_mu == nullptr) {
    uros_mu = xSemaphoreCreateRecursiveMutex();
  }
  if (heading_mu == nullptr) {
    heading_mu = xSemaphoreCreateRecursiveMutex();
  }
  // DIAG WiFiUDP must not race micro-ROS WiFiUDP (pbuf_free assert).
  rover_diag_set_net_guard(
      [](uint32_t timeout_ms) -> bool {
        return uros_lock(pdMS_TO_TICKS(timeout_ms));
      },
      []() { uros_unlock(); });
  rover_diag_begin(reset_reason_str(esp_reset_reason()));
  Serial.printf("Reset reason: %s (%d)\n", reset_reason_str(esp_reset_reason()),
                static_cast<int>(esp_reset_reason()));
#ifdef ROVER_TDISPLAY_S3
  snprintf(boot_reason_buf, sizeof(boot_reason_buf), "RST:%s",
           reset_reason_str(esp_reset_reason()));
  boot_reason_until_ms = millis() + 15000;
#endif

#if !defined(ROVER_MICROROS_WIFI)
  PiSerial.begin(PI_UART_BAUD, SERIAL_8N1, PI_UART_RX, PI_UART_TX);
#endif
  status_led.begin(STATUS_LED_PIN);
  status_led.set_state(LedState::kBoot);
  heading.begin();
  motion.begin();

#ifdef ROVER_TDISPLAY_S3
  estop.begin(PIN_BUTTON_ESTOP);
  go_button.begin(PIN_BUTTON_GO);
  battery.begin(PIN_BAT_ADC, BAT_ADC_SCALE, BAT_VOLT_LOW, BAT_VOLT_CRITICAL);
#if defined(ROVER_MCP_IR)
  mcp_ir.begin(MPU_SDA, MPU_SCL);
  ir_i2c_scan = scanI2cBus();
  Serial.print("I2C scan:");
  for (uint8_t i = 0; i < ir_i2c_scan.count; i++) {
    Serial.printf(" 0x%02x", ir_i2c_scan.addrs[i]);
  }
  if (ir_i2c_scan.count == 0) {
    Serial.print(" (none)");
  }
  Serial.println();
  if (mcp_ir.body_ok()) {
    mcp_ir.logBodyIoState();
    Serial.printf("MCP body OK (I2C SDA=%d SCL=%d)\n", MPU_SDA, MPU_SCL);
  } else {
    Serial.printf("MCP body missing SDA=%d SCL=%d scan:", MPU_SDA, MPU_SCL);
    for (uint8_t i = 0; i < ir_i2c_scan.count; i++) {
      Serial.printf(" 0x%02x", ir_i2c_scan.addrs[i]);
    }
    Serial.println();
  }
#endif
  if (pca9685.begin(PCA9685_ADDR)) {
    Serial.printf("PCA9685 OK @ 0x%02x sonar pan ch %d\n",
                  (unsigned)PCA9685_ADDR, (int)SONAR_SERVO_CHANNEL);
  } else {
    Serial.println("PCA9685 not found — pan servo unavailable");
  }
#if defined(ROVER_SONAR)
  bool start_pan_task = false;
  if (sonar.begin(SONAR_TRIG_PIN, SONAR_ECHO_PIN)) {
    rover_sonar.begin(&sonar, pca9685.ok() ? &pca9685 : nullptr);
    // Load persisted pan timing calibration (optional).
    if (!prefs_ok) {
      prefs_ok = prefs.begin("rover", false);
    }
    if (prefs_ok) {
      const float ms_deg = prefs.getFloat("pan_ms_deg", NAN);
      if (isfinite(ms_deg) && ms_deg > 0.5f && ms_deg < 12.0f) {
        rover_sonar.set_cal_ms_per_deg(ms_deg);
        rover_diag_event("pan_cal load ms/deg=%.2f", ms_deg);
      }
    }
#if ROVER_BOOT_PAN_SWEEP
    rover_sonar.boot_full_sweep();
#endif
    Serial.printf("Sonar OK TRIG=%d ECHO=%d pan ch %d\n", SONAR_TRIG_PIN, SONAR_ECHO_PIN,
                  (int)SONAR_SERVO_CHANNEL);
    start_pan_task = true;
  } else {
    Serial.println("WARN: sonar init failed");
  }
#endif
#if defined(ROVER_MCP_IR)
  // Keep L8 off the shared 0x29 while side L1X enumerate (L8 and L1X both default 0x29).
  mcp_ir.set_vl53l8_lpn(false);
  delay(30);
#endif
#if defined(ROVER_VL53L)
  // Extra settle after MCP GPIO programming — telem shows ~half of boots L=-- R=--.
  delay(80);
  if (!side_tof.begin(&mcp_ir)) {
    Serial.println("WARN: VL53 init failed — retry once after XSHUT settle");
    delay(250);
    if (!side_tof.begin(&mcp_ir)) {
      Serial.println("WARN: VL53 init failed — loop() will keep retrying for ~60s");
    }
  }
#endif
#if defined(ROVER_MCP_IR)
  // Side L1X must own 0x30/0x31 before L8 joins at 0x29. If side enum failed, keep L8 off
  // so a wedged 0x29 device cannot stall the shared MPU/MCP Wire bus.
  const bool side_tof_ready =
#if defined(ROVER_VL53L)
      side_tof.ok();
#else
      true;
#endif
  if (side_tof_ready) {
    mcp_ir.set_vl53l8_lpn(true);
    delay(20);
    {
      const I2cScanResult l8scan = scanI2cBus();
      bool saw_l8 = false;
      for (uint8_t i = 0; i < l8scan.count; i++) {
        if (l8scan.addrs[i] == 0x29) saw_l8 = true;
      }
      Serial.printf("VL53L8CX LPn=GPA3 %s (expect 0x29)\n", saw_l8 ? "OK" : "not on bus yet");
    }
  } else {
    mcp_ir.set_vl53l8_lpn(false);
    Serial.println("VL53L8CX skipped — side VL53 not ready (avoid 0x29 bus fight)");
    rover_diag_event("vl53l8 skip side_not_ready");
  }
#endif
#if defined(ROVER_VL53L8)
  if (side_tof_ready) {
    if (!front_tof.begin()) {
      Serial.println("WARN: VL53L8CX ranging failed — retry once after LPn cycle");
#if defined(ROVER_MCP_IR)
      mcp_ir.set_vl53l8_lpn(false);
      delay(80);
      mcp_ir.set_vl53l8_lpn(true);
      delay(80);
#endif
      if (!front_tof.begin()) {
        Serial.println("WARN: VL53L8CX ranging failed — check SPI_I2C_N=GND, LPn=GPA3, shroud on");
#if defined(ROVER_MCP_IR)
        mcp_ir.set_vl53l8_lpn(false);
#endif
      }
    }
  }
#endif
#if defined(ROVER_VL53L) || defined(ROVER_VL53L8)
  // Core 1 with Arduino loop — keep WiFi core 0 free. Stack sized for rcl_publish.
  xTaskCreatePinnedToCore(tof_pub_task, "tof", 16384, nullptr, 1, &tof_task_handle, 1);
  Serial.println("tof task: poll+pub ~10 Hz core1 stack16k (HARD power cycle after OTA)");
#endif
#if defined(ROVER_SONAR)
  if (start_pan_task) {
    xTaskCreatePinnedToCore(
        [](void*) {
          for (;;) {
            rover_sonar.update_pan_wiggle(millis());
            vTaskDelay(pdMS_TO_TICKS(20));
          }
        },
        "pan_wiggle", 3072, nullptr, 1, &pan_task_handle, 0);
    rover_diag_set_pan_task(pan_task_handle);
  }
#endif
#if defined(ROVER_PERIPH)
  rover_periph.begin(PIN_ROVER_SPEAKER, PIN_ROVER_RING);
  pinMode(SONAR_TRIG_PIN, INPUT_PULLUP);
  pinMode(SONAR_ECHO_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SONAR_TRIG_PIN), direct_left_isr, RISING);
  attachInterrupt(digitalPinToInterrupt(SONAR_ECHO_PIN), direct_right_isr, RISING);
  g_encoder_isr_ok = true;
  Serial.printf("TEST ticks L GPIO %d R GPIO %d\n", SONAR_TRIG_PIN, SONAR_ECHO_PIN);
#endif
#endif

#ifdef ROVER_TDISPLAY_S3
  if (ir_beacon.begin(IR_TX_PIN, IR_TX_HZ, IR_TX_LEDC_CHANNEL)) {
    ir_beacon.set_enabled(IR_TX_DEFAULT_ON);
    Serial.printf("IR beacon %u Hz GPIO %d (%s, mod=%d)\n", (unsigned)IR_TX_HZ, IR_TX_PIN,
                  IR_TX_DEFAULT_ON ? "on" : "off", (int)IR_TX_MODULATE);
  } else {
    Serial.printf("WARN: IR beacon PWM failed on GPIO %d\n", IR_TX_PIN);
  }
#endif

  Serial.printf("Motors: A/LEFT dir=%d pwm=%d  B/RIGHT dir=%d pwm=%d @%uHz\n", DIR_L, PWM_L,
                DIR_R, PWM_R, (unsigned)PWM_FREQ_HZ);
  if (!drv.begin(DIR_L, PWM_L, DIR_R, PWM_R)) {
    Serial.println("FAIL: LEDC attach — check PWM pins");
  }
  xTaskCreatePinnedToCore(
      [](void *) {
        for (;;) {
          const uint32_t t = millis();
#ifdef ROVER_TDISPLAY_S3
          estop.poll(t);
          const bool cut =
              estop.active() || battery.critical() || (t < stall_block_until);
#else
          const bool cut = false;
#endif
          if (cut) {
            drv.hard_stop();
          } else {
            drv.tick();
            update_wheel_tick_dirs();
          }
          vTaskDelay(pdMS_TO_TICKS(5));
        }
      },
      "safety_drv", 3072, nullptr, 5, &safety_drive_task_handle, 1);

#ifdef ROVER_TDISPLAY_S3
  display.begin();
#if !defined(ROVER_MICROROS_WIFI)
  ota.begin("rover-esp");
#endif
  ui.mode = "boot";
#endif

  if (mpu.begin(MPU_SDA, MPU_SCL)) {
    Serial.println("MPU6050 OK");
    calibrate_gyro();
  } else {
    Serial.println("MPU6050 not found at boot — will retry (no error tone yet)");
  }
  // Was 6144 on core0@pri4: stack overflow + WiFi-core contention → silent reboot
  // every 30–90s (BOOT_WIFI, no panic in telem). 16k on core1@pri3 with deferred
  // bump/stall keeps rates without killing the box.
  xTaskCreatePinnedToCore(imu_diag_task, "imu_diag", 16384, nullptr, 3,
                          &imu_diag_task_handle, 1);
  Serial.println("imu_diag task: IMU~20 Hz tick25 / DIAG deferred loop (HARD power cycle after OTA)");

#if defined(ROVER_MICROROS_WIFI)
#ifndef ROVER_AGENT_IP
#define ROVER_AGENT_IP "192.168.3.172"
#endif
#ifndef ROVER_AGENT_PORT
#define ROVER_AGENT_PORT 8888
#endif
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("rover-esp");
  IPAddress rover_agent_ip;
  rover_agent_ip.fromString(ROVER_AGENT_IP);
  // Strongest AP at join + app-level roam when signal is weak (multi-AP same SSID).
  rover_wifi_sta_common_setup(0);  // 0 = leave TX power at the driver's auto/default
  rover_wifi_roam_init(ROVER_WIFI_SSID, ROVER_WIFI_PASS);
  // The link manager (wifi_roam) owns association and endless re-joins; the micro-ROS UDP transport is
  // registered without the library's own WiFi.begin() + blocking wait (that loop never re-joined).
  rover_wifi_link_begin();
  {
    const uint32_t t0 = millis();
    while (!rover_wifi_link_up() && (millis() - t0) < 20000UL) {
      rover_wifi_roam_tick(millis());
      delay(50);
    }
  }
  {
    static struct micro_ros_agent_locator locator;
    locator.address = rover_agent_ip;
    locator.port = ROVER_AGENT_PORT;
    rmw_uros_set_custom_transport(false, (void *)&locator, platformio_transport_open,
                                  platformio_transport_close, platformio_transport_write,
                                  platformio_transport_read);
  }
  WiFi.setSleep(WIFI_PS_NONE);
  Serial.printf("WiFi -> server agent %s:%d  ESP IP=%s\n", ROVER_AGENT_IP, ROVER_AGENT_PORT,
                WiFi.localIP().toString().c_str());
#if defined(ROVER_PERIPH)
  rover_boot_beep_note_wifi();
#endif
  rover_batt_http_begin();
  rover_diag_wifi_ready(reset_reason_str(esp_reset_reason()));
#ifdef ROVER_TDISPLAY_S3
  ota.beginConnected("rover-esp");
#endif
#if defined(ROVER_VL53L8)
  static const RoverCmdMixPort kMixPort = {
      []() { return mpu.ok(); },
      []() { return heading_lock(); },
      []() { heading_unlock(); },
      [](float yr, float mix_dt, float lin, float ang) { return heading.correct(yr, mix_dt, lin, ang); },
      []() { heading.disarm(); },
      []() { return front_tof.ok(); },
      []() { return front_tof.range_center_m(); },
  };
#else
  static const RoverCmdMixPort kMixPort = {
      []() { return mpu.ok(); },
      []() { return heading_lock(); },
      []() { heading_unlock(); },
      [](float yr, float mix_dt, float lin, float ang) { return heading.correct(yr, mix_dt, lin, ang); },
      []() { heading.disarm(); },
  };
#endif
  rover_cmd_mix_set_port(&kMixPort);
#if defined(ROVER_MICROROS_WIFI) && defined(ENABLE_PS4_ESPNOW)
  rover_ps4_set_drive_fn(ps4_drive_fn);
  rover_ps4_espnow_begin();
#endif
#else
  set_microros_serial_transports(PiSerial);
  Serial.printf("Waiting for micro-ROS agent on UART (RX=%d TX=%d @%u)...\n", PI_UART_RX,
                PI_UART_TX, (unsigned)PI_UART_BAUD);
#endif
  status_led.set_state(LedState::kWaitAgent);
  delay(1000);
}

void loop() {
  rover_batt_http_tick(battery.voltage());
  const uint32_t now = millis();
  static uint32_t prev = now;
  const float dt = (now - prev) / 1000.0f;
  prev = now;

#ifdef ROVER_TDISPLAY_S3
  go_button.poll(now);
  battery.update(now);
#if !defined(ROVER_MCP_IR)
  ir_beacon.tick();
#endif
  ota.tick();
  if (ota.busy()) {
    // Flash writes + micro-ROS/display in the same loop starve ArduinoOTA.
    while (ota.busy()) {
      spin_ros_input();
      ota.tick();
      yield();
    }
    return;
  }
  if (estop.active() || battery.critical()) {
    force_stop(estop.active() ? "E-STOP" : "low battery");
  }

  const bool menu_open = mode_menu_open || power_menu_open;
  go_button.set_multi_tap_enabled(!menu_open && !pi_session_sub_value);
  const RoverButtonEvent go_ev = go_button.take_event();
  handle_go_button_event(go_ev, now);

  const RoverButtonEvent estop_ev = estop.take_event();
  if (estop_ev == kBtnEstopLong) {
    flash_key_feedback(now);
    mode_menu_open = false;
    power_menu_open = false;
    publish_button_event(kBtnEstopLong);
  }
#endif

  handle_ros_state();
#if defined(ROVER_MICROROS_WIFI)
  rover_wifi_roam_tick(now);
#endif

#if defined(ROVER_MCP_IR)
  poll_mcp_ir(now);
#endif

  // IMU sample/heading/publish owned by imu_diag_task (rate-accurate).
  const bool imu_ok = last_imu_ok;
  (void)imu_ok;
  const float ax = last_imu_ax;
  const float ay = last_imu_ay;
  const float az = last_imu_az_g;
  const float gx = last_imu_gx;
  const float gy = last_imu_gy;
  const float gz = last_imu_gz;
  const float yaw_rate = last_yaw_rate;
  const float yaw_deg = last_imu_yaw_deg;
  (void)gx;
  (void)gy;
  (void)gz;

  if (ros_state == RosState::kConnected) {
#if defined(ROVER_SONAR)
    {
      constexpr uint32_t CMD_TIMEOUT_MS = 400;
      const bool cmd_fresh = (now - last_drive_ms) <= CMD_TIMEOUT_MS;
      float s_lin = cmd_fresh ? last_lin : 0.0f;
      float s_ang = cmd_fresh ? last_ang : 0.0f;
      if (sonar_scan_hold()) {
        s_lin = 0.0f;
        s_ang = 0.0f;
      }
      const bool body_moving =
          fabsf(drv.cur_left()) > 0.04f || fabsf(drv.cur_right()) > 0.04f;
      sonar_drive_override =
          rover_sonar.tick(now, s_lin, s_ang, body_moving, yaw_deg, &s_lin, &s_ang);
      sonar_drive_lin = s_lin;
      sonar_drive_ang = s_ang;
    }
#endif

#ifdef ROVER_TDISPLAY_S3
    if (now < button_priority_until) {
      for (int i = 0; i < 4; i++) {
        spin_ros_input();
      }
    } else {
      spin_ros_input();
    }
#else
    spin_ros_input();
#endif

    if (imu_bump_pending) {
      imu_bump_pending = false;
      publish_bump_event("IMU jerk");
    }
    if (imu_stall_pending) {
      imu_stall_pending = false;
      diag_stall_count++;
      stall_msg.data = true;
      RCSOFTCHECK(rcl_publish(&stall_pub, &stall_msg, NULL));
      status_led.trigger(LedEvent::kStall);
      Serial.println("EVENT stall — motors cut locally");
      force_stop("stall");
#ifdef ROVER_TDISPLAY_S3
      ui.stall = true;
      stall_block_until = millis() + 2500;
#if defined(ROVER_PERIPH)
      rover_periph.notify_stall();
#endif
#endif
    }

#if defined(ROVER_SONAR)
    static uint32_t last_sonar_pub = 0;
    if (now - last_sonar_pub >= 100) {
      last_sonar_pub = now;
      const float rng = rover_sonar.range_m();
      sonar_range_msg.range = (rng > 0.0f) ? rng : std::numeric_limits<float>::quiet_NaN();
      sonar_range_msg.header.stamp.sec = static_cast<int32_t>(now / 1000);
      sonar_range_msg.header.stamp.nanosec = static_cast<uint32_t>((now % 1000) * 1000000UL);
      RCSOFTCHECK(rcl_publish(&sonar_range_pub, &sonar_range_msg, NULL));
      sonar_pan_msg.data = rover_sonar.pan_deg();
      RCSOFTCHECK(rcl_publish(&sonar_pan_pub, &sonar_pan_msg, NULL));
      sonar_avoid_msg.data = rover_sonar.avoid_active();
      RCSOFTCHECK(rcl_publish(&sonar_avoid_pub, &sonar_avoid_msg, NULL));
    }
    uint8_t escape_id = 0;
    if (rover_sonar.take_escape_event(&escape_id)) {
      sonar_escape_event_msg.data = escape_id;
      sonar_escape_turn_msg.data = rover_sonar.escape_turn_sign();
      sonar_escape_best_deg_msg.data = rover_sonar.escape_best_deg();
      sonar_escape_best_m_msg.data = rover_sonar.escape_best_m();
      RCSOFTCHECK(rcl_publish(&sonar_escape_event_pub, &sonar_escape_event_msg, NULL));
      RCSOFTCHECK(rcl_publish(&sonar_escape_turn_pub, &sonar_escape_turn_msg, NULL));
      RCSOFTCHECK(rcl_publish(&sonar_escape_best_deg_pub, &sonar_escape_best_deg_msg, NULL));
      RCSOFTCHECK(rcl_publish(&sonar_escape_best_m_pub, &sonar_escape_best_m_msg, NULL));
#if defined(ROVER_PERIPH)
      rover_periph.notify_escape();
#endif
    }
#endif

#if defined(ROVER_VL53L) || defined(ROVER_VL53L8)
    // ToF poll+/rover/tof/* publish owned by tof_pub_task.
#endif
    // IMU publish + motion bump/stall handled in imu_diag_task.

    // Low-rate false heartbeat so bump/stall stay alive without events.
    static uint32_t last_bump_stall_hb = 0;
    if (ros_state == RosState::kConnected && (now - last_bump_stall_hb >= 1000)) {
      last_bump_stall_hb = now;
      bump_msg.data = false;
      RCSOFTCHECK(rcl_publish(&bump_pub, &bump_msg, NULL));
      stall_msg.data = false;
      RCSOFTCHECK(rcl_publish(&stall_pub, &stall_msg, NULL));
    }

    static uint32_t last_bat_pub = 0;
    if (now - last_bat_pub >= 1000) {
      last_bat_pub = now;
      battery_msg.data = battery.voltage();
      RCSOFTCHECK(rcl_publish(&battery_pub, &battery_msg, NULL));
    }
  }

  apply_drive(yaw_rate, dt);

  // IMU retry: boot-only detect left IMU dead forever after a slow power-up.
  if (!mpu.ok()) {
    static uint32_t last_imu_retry = 0;
    if (now - last_imu_retry >= 3000) {
      last_imu_retry = now;
      imu_retry_count++;
      if (mpu.begin(MPU_SDA, MPU_SCL)) {
        Serial.printf("[diag %lu] MPU6050 OK on retry #%lu\n", (unsigned long)now,
                      (unsigned long)imu_retry_count);
        calibrate_gyro();
      }
    }
  }
  {
    static uint32_t last_diag_pub = 0;
    if (ros_state == RosState::kConnected && entities_ok && (now - last_diag_pub >= 1000)) {
      last_diag_pub = now;
      char scan[64] = "";
#if defined(ROVER_TDISPLAY_S3) && defined(ROVER_MCP_IR)
      {
        size_t o = 0;
        for (uint8_t i = 0; i < ir_i2c_scan.count && o + 6 < sizeof(scan); i++) {
          o += snprintf(scan + o, sizeof(scan) - o, "%s%02x", i ? "," : "", ir_i2c_scan.addrs[i]);
        }
      }
      const int mcp_ok = (int)mcp_ir.ok();
#else
      const int mcp_ok = -1;
#endif
      const char* imu_gate = !mpu.ok() ? "mpu_not_ok" : "none";
      const char* tick_gate = "none";
      auto pub_diag = [](int n) {
        if (n < 0) n = 0;
        if (n > DRIVE_DIAG_MAX) n = DRIVE_DIAG_MAX;  // snprintf truncated; never exceed the best-effort MTU
        drive_diag_msg.data.data = drive_diag_buf;
        drive_diag_msg.data.size = (size_t)n;
        drive_diag_msg.data.capacity = sizeof(drive_diag_buf);
        if (uros_lock()) {
          RCSOFTCHECK(rcl_publish(&drive_diag_pub, &drive_diag_msg, NULL));
          uros_unlock();
        }
      };
      // part=h: board health, micro-ROS link and Wi-Fi.
      int n = snprintf(drive_diag_buf, sizeof(drive_diag_buf),
               "part=h t=%lu mpu=%d imu_retry=%lu imu_gate=%s i2c43_44=[%s] mcp=%d "
               "ent=%d sup=%d up=%lu lost=%lu fail=%lu@%d rc=%d miss=%lu rssi=%d bat=%.2f heap=%u "
               "ring_l8_rx=%lu ring_l8_age=%ld ring_side_rx=%lu ring_front=%.2f",
               (unsigned long)now, (int)mpu.ok(), (unsigned long)imu_retry_count, imu_gate,
               scan, mcp_ok, (int)entities_ok, (int)support_ok,
               (unsigned long)uros_diag_up, (unsigned long)uros_diag_lost,
               (unsigned long)uros_diag_fail, uros_diag_fail_line, uros_diag_fail_rc,
               (unsigned long)uros_diag_miss_total, WiFi.RSSI(),
#ifdef ROVER_TDISPLAY_S3
               battery.voltage(),
#else
               0.0f,
#endif
               (unsigned)ESP.getFreeHeap(),
#if defined(RING_REMOTE_TOF)
               (unsigned long)ring_l8_rx,
               ring_l8_last_ms ? (long)(now - ring_l8_last_ms) : -1L,
               (unsigned long)ring_side_rx,
               ring_l8_data[3] > 0.0f ? ring_l8_data[3] : -1.0f
#else
               0UL, -1L, 0UL, -1.0f
#endif
               );
#if defined(ROVER_MICROROS_WIFI)
      if (n >= 0 && n < DRIVE_DIAG_MAX) {
        const int m = snprintf(drive_diag_buf + n, sizeof(drive_diag_buf) - n,
               " bssid=%02X roams=%lu ch=%d scans=%lu/%lu wdisc=%lu ps=%d kv=%d wrej=%lu wrsn=%u watt=%lu",
               rover_wifi_bssid_last_octet(), (unsigned long)rover_wifi_roam_count(), (int)WiFi.channel(),
               (unsigned long)rover_wifi_scan_done_count(), (unsigned long)rover_wifi_app_scan_count(),
               (unsigned long)rover_wifi_disconnect_count(), rover_wifi_ps_mode(), rover_wifi_rm_btm_bits(),
               (unsigned long)rover_wifi_link_epoch(), (unsigned)rover_wifi_link_last_reason(),
               (unsigned long)rover_wifi_link_attempts());
        if (m > 0) n += m;
      }
      if (n >= 0 && n < DRIVE_DIAG_MAX) {
        const uint32_t ra = rover_wifi_last_roam_age_s();
        const int m = snprintf(drive_diag_buf + n, sizeof(drive_diag_buf) - n,
               " qr=%lu qs=%lu lq=%d lr=%c%02X>%02X@%ld",
               (unsigned long)rover_wifi_qroam_count(), (unsigned long)rover_wifi_qscan_count(),
               rover_wifi_link_bad_samples(), rover_wifi_last_roam_why(), rover_wifi_last_roam_from(),
               rover_wifi_last_roam_to(), ra == 0xFFFFFFFFu ? -1L : (long)ra);
        if (m > 0) n += m;
      }
      pub_diag(n);
      // part=w: last roam scan (same-SSID APs, current AP as measured by the scan, best other AP) and RSSI staleness.
      n = snprintf(drive_diag_buf, sizeof(drive_diag_buf),
               "part=w t=%lu rssi_live=%d ra=%d rsame=%lu srj=%lu late=%lu sn=%d scur=%d sbest=%02X sbr=%d sres=%c sage=%ld",
               (unsigned long)now, WiFi.RSSI(), rover_wifi_roam_rssi_avg(), (unsigned long)rover_wifi_rssi_same_s(),
               (unsigned long)rover_wifi_stale_rejoins(), (unsigned long)rover_wifi_scan_late_count(), rover_wifi_last_scan_n(), rover_wifi_last_scan_cur_rssi(),
               rover_wifi_last_scan_best_octet(), rover_wifi_last_scan_best_rssi(), rover_wifi_last_scan_result(),
               (long)rover_wifi_last_scan_age_s());
#endif
      pub_diag(n);
      // part=d: drive state, wheel commands (rover_odom reads tgt/cur + ps4_man from this line), ticks, PS4.
      const int now_ms_i = (int)millis();
      n = snprintf(drive_diag_buf, sizeof(drive_diag_buf),
               "part=d t=%lu estop=%d batcrit=%d sblk=%ld ses=%d lin=%.2f ang=%.2f tgt=%.2f/%.2f cur=%.2f/%.2f "
               "stalls=%lu bumps=%lu cmds=%lu drop=%lu ticksL=%lu ticksR=%lu tick_pubs=%lu tick_gate=%s",
               (unsigned long)now,
#ifdef ROVER_TDISPLAY_S3
               (int)estop.active(), (int)battery.critical(),
#else
               0, 0,
#endif
               (long)((int)stall_block_until - now_ms_i), (int)pi_session_sub_value, last_lin, last_ang,
               drv.tgt_left(), drv.tgt_right(), drv.cur_left(), drv.cur_right(),
               (unsigned long)diag_stall_count, (unsigned long)diag_bump_count,
               (unsigned long)diag_cmd_count, (unsigned long)diag_cmd_drop,
               (unsigned long)direct_left_ticks, (unsigned long)direct_right_ticks,
               (unsigned long)tick_pub_count, tick_gate);
#if defined(ROVER_MICROROS_WIFI) && defined(ENABLE_PS4_ESPNOW)
      if (n >= 0 && n < DRIVE_DIAG_MAX) {
        RoverPs4LinkStatus ps4s{};
        rover_ps4_link_status(&ps4s);
        const int p4 = snprintf(
            drive_diag_buf + n, sizeof(drive_diag_buf) - n,
            " ps4_link=%d ps4_man=%d ps4_age=%lu ps4_ch=%u ps4_rx=%lu ps4_ack=%lu ps4_ackdrop=%lu",
            (int)ps4s.linked, (int)ps4s.manual,
            ps4s.last_pkt_age_ms == UINT32_MAX ? 0UL : (unsigned long)ps4s.last_pkt_age_ms,
            (unsigned)ps4s.channel, (unsigned long)ps4s.rx_count, (unsigned long)ps4s.ack_tx,
            (unsigned long)ps4s.ack_drop);
        if (p4 > 0) n += p4;
      }
#endif
      pub_diag(n);
    }
  }

  static uint32_t last_hb = 0;
  if (now - last_hb > 2000) {
    last_hb = now;
    const char *st = (ros_state == RosState::kConnected) ? "up"
                   : (ros_state == RosState::kWaitAgent) ? "wait"
                                                         : "link";
    Serial.printf("hb [%s] lin=%.2f ang=%.2f L=%.2f R=%.2f", st, last_lin, last_ang,
                  drv.cur_left(), drv.cur_right());
#ifdef ROVER_TDISPLAY_S3
    Serial.printf(" bat=%.2fV", battery.voltage());
    if (estop.active()) Serial.print(" ESTOP");
    Serial.printf(" pi=%lus", last_pi_traffic_ms ? (unsigned long)((now - last_pi_traffic_ms) / 1000) : 999UL);
#if defined(ENABLE_PS4_ESPNOW)
    {
      RoverPs4LinkStatus ps4s{};
      rover_ps4_link_status(&ps4s);
      Serial.printf(" ps4=%d man=%d age=%lu rx=%lu ack=%lu", (int)ps4s.linked, (int)ps4s.manual,
                    ps4s.last_pkt_age_ms == UINT32_MAX ? 9999UL
                                                         : (unsigned long)ps4s.last_pkt_age_ms,
                    (unsigned long)ps4s.rx_count, (unsigned long)ps4s.ack_tx);
    }
#endif
#endif
    Serial.printf(" mpu=%d ent=%d sup=%d up=%lu lost=%lu fail=%lu@%d miss=%lu rssi=%d",
                  (int)mpu.ok(), (int)entities_ok, (int)support_ok,
                  (unsigned long)uros_diag_up, (unsigned long)uros_diag_lost,
                  (unsigned long)uros_diag_fail, uros_diag_fail_line,
                  (unsigned long)uros_diag_miss_total, WiFi.RSSI());
    Serial.println();
  }

#if defined(ROVER_SONAR)
  {
    static uint8_t last_snap_count = 0;
    const uint8_t snaps = rover_sonar.cal_snap_count();
    if (snaps > last_snap_count) {
      const uint8_t i = snaps - 1;
      rover_diag_event("cal_snap pan=%.0f rng=%.2f", rover_sonar.cal_snap_pan(i),
                       rover_sonar.cal_snap_range(i));
      last_snap_count = snaps;
    } else if (snaps < last_snap_count) {
      last_snap_count = snaps;
    }
  }
#endif

#if defined(ROVER_SONAR)
  update_session_cal_sweep(now);
#endif

#if defined(ROVER_PERIPH)
  rover_periph.tick(now);
#if defined(ROVER_SONAR)
  if (pi_session_sub_value || rover_sonar.cal_sweep_active()) {
    // Side ToF overlay (left/right) onto the ring.
#if defined(ROVER_VL53L)
    if (side_tof.ok()) {
      bool okL = side_tof.left_ok();
      bool okR = side_tof.right_ok();
      float l = okL ? side_tof.range_left_m() : -1.0f;
      float r = okR ? side_tof.range_right_m() : -1.0f;
#if ROVER_VL53_SWAP_LR
      const float t_m = l;
      l = r;
      r = t_m;
#endif
      rover_periph.note_side_tof(now, l, r);
    }
#endif
    rover_periph.tick_sonar_map(now, rover_sonar.pan_deg(), rover_sonar.range_m(),
                                rover_sonar.cal_sweep_active());
  }
#else
  // Sonar is off (GPIO 11/12 are wheel ticks). Still paint L8 + side ToF.
#if defined(ROVER_VL53L)
  if (side_tof.ok()) {
    bool okL = side_tof.left_ok();
    bool okR = side_tof.right_ok();
    float l = okL ? side_tof.range_left_m() : -1.0f;
    float r = okR ? side_tof.range_right_m() : -1.0f;
#if ROVER_VL53_SWAP_LR
    const float t_m = l;
    l = r;
    r = t_m;
#endif
    rover_periph.note_side_tof(now, l, r);
  }
#endif
#if defined(RING_REMOTE_TOF)
  if (ring_rear_ms && (now - ring_rear_ms) < 2500) {
    rover_periph.note_rear_sectors(now, ring_rear_m[0], ring_rear_m[1], ring_rear_m[2]);
  }
  if (ring_l8_pending) {
    ring_l8_pending = false;
    float c[8];
    for (int i = 0; i < 8; i++) c[i] = ring_l8_data[i];
    rover_periph.note_l8_cols(now, c, 8);
  }
  if (ring_side_pending) {
    ring_side_pending = false;
    rover_periph.note_side_tof(now, ring_side_l, ring_side_r);
  }
#endif
  rover_periph.tick_distance_ring(now);
#endif
#endif

#if defined(ROVER_PERIPH)
  {
    // Encoders are the GPIO tick ISRs, not the MCP expander (MCP may be absent).
    rover_boot_beep_set_local(mpu.ok(), g_encoder_isr_ok);
#if defined(RING_REMOTE_TOF)
    const uint32_t now_beep = now;
    const bool st_fresh = ring_status_ms && (now_beep - ring_status_ms) < 3000;
    // Presence only: a recent topic or Pro S3 init flag. No-target / out of range is OK.
    const bool l8_ok = ring_health_flags ? ring_l8_dev_ok
        : ((ring_l8_last_ms && (now_beep - ring_l8_last_ms) < 3000) || ring_l8_frames > 0);
    const bool lidar_ok = ring_health_flags ? ring_lidar_dev_ok
        : (ring_rear_ms && (now_beep - ring_rear_ms) < 3000);
    const bool pca_ok = st_fresh && ring_pca_ok;
    const bool tl_ok = ring_health_flags ? ring_tl_dev_ok
        : (ring_tl_valid || (ring_tl_last_ms && (now_beep - ring_tl_last_ms) < 3000));
    const bool tr_ok = ring_health_flags ? ring_tr_dev_ok
        : (ring_tr_valid || (ring_tr_last_ms && (now_beep - ring_tr_last_ms) < 3000));
    rover_boot_beep_set_remote(st_fresh, pca_ok, lidar_ok, l8_ok, tl_ok, tr_ok, entities_ok);
#else
    rover_boot_beep_set_remote(false, false, false, false, false, false, entities_ok);
#endif
    rover_boot_beep_tick(now);
  }
#endif

  update_status_led(now);

#ifdef ROVER_TDISPLAY_S3
  ui.bat_v = battery.voltage();
  ui.bat_low = battery.low();
  ui.bat_critical = battery.critical();
  ui.ax = ax;
  ui.ay = ay;
  ui.az = az;
  ui.yaw_rate = yaw_rate;
  ui.cmd_lin = last_lin;
  ui.cmd_ang = last_ang;
  ui.motor_l = drv.cur_left();
  ui.motor_r = drv.cur_right();
  ui.link_state = link_state_code();
  ui.estop = estop.active();
  ui.mode_menu = mode_menu_open;
  ui.power_menu = power_menu_open;
  ui.drive_mode = static_cast<uint8_t>(selected_drive_mode);
  ui.power_action = static_cast<uint8_t>(selected_power_action);
  ui.menu_hint_until_ms = menu_saved_flash_until;
  ui.key_flash_until_ms = key_flash_until;
  ui.tap_progress = go_button.active_tap_count();
#if defined(ENABLE_PS4_ESPNOW)
  {
    RoverPs4LinkStatus ps4s{};
    rover_ps4_link_status(&ps4s);
    ui.ps4_linked = ps4s.linked;
    ui.ps4_manual = ps4s.manual;
    ui.ps4_pkt_age_ms = ps4s.last_pkt_age_ms;
  }
#endif
  update_pi_bridge_state(now);
  if (pi_session_sub_value) {
    mode_menu_open = false;
    power_menu_open = false;
  }
#if defined(ENABLE_OTA)
  ui.ota_state = static_cast<int>(ota.state());
  ui.wifi_ip = ota.ip();
#endif
#if defined(ROVER_MCP_IR)
  ui.ir_enabled = true;
  ui.ir_sda_pin = MPU_SDA;
  ui.ir_scl_pin = MPU_SCL;
  ui.ir_ok = mcp_ir.ok();
  ui.ir_out_ok = mcp_ir.body_ok();
  ui.ir_inputs = mcp_ir.read_inputs();
  ui.ir_wheels_on = ir_wheels_on;
  mcp_ir.readBodyIoState(ui.ir_body_iodir, ui.ir_body_olat, ui.ir_body_gpio);
  ui.ir_i2c_count = ir_i2c_scan.count;
  for (uint8_t i = 0; i < 8; i++) {
    ui.ir_i2c_addrs[i] = (i < ir_i2c_scan.count) ? ir_i2c_scan.addrs[i] : 0;
  }
#endif
#if defined(ROVER_SONAR)
  ui.sonar_enabled = true;
  ui.sonar_pan_deg = rover_sonar.pan_deg();
  ui.sonar_range_m = rover_sonar.range_m();
  ui.sonar_cal_active = rover_sonar.cal_sweep_active();
  ui.sonar_cal_snap_count = rover_sonar.cal_snap_count();
  for (uint8_t i = 0; i < 4; i++) {
    if (i < ui.sonar_cal_snap_count) {
      ui.sonar_cal_snap_pan[i] = rover_sonar.cal_snap_pan(i);
      ui.sonar_cal_snap_range[i] = rover_sonar.cal_snap_range(i);
    } else {
      ui.sonar_cal_snap_pan[i] = 0.0f;
      ui.sonar_cal_snap_range[i] = -1.0f;
    }
  }
  ui.sonar_cal_summary_until_ms = sonar_cal_summary_until_ms;
#endif
#if defined(ROVER_VL53L)
  ui.tof_enabled = true;
  ui.tof_left_ok = side_tof.left_ok();
  ui.tof_right_ok = side_tof.right_ok();
  ui.tof_left_m = side_tof.range_left_m();
  ui.tof_right_m = side_tof.range_right_m();
#endif
#if defined(ROVER_VL53L8)
  ui.tof_front_ok = front_tof.ok();
  ui.tof_front_m = front_tof.range_center_m();
#endif
#if defined(RING_REMOTE_TOF)
  {
    ui.sonar_enabled = false;
    ui.tof_enabled = true;
    ui.tof_left_ok = ring_side_l > 0.0f;
    ui.tof_right_ok = ring_side_r > 0.0f;
    ui.tof_left_m = ring_side_l;
    ui.tof_right_m = ring_side_r;
    ui.l8_enabled = true;
    ui.l8_fresh = ring_l8_change_ms && (now - ring_l8_change_ms) < 1000 && (now - ring_l8_last_ms) < 1000;
    for (int i = 0; i < 8; i++) ui.l8[i] = ring_l8_data[i];
  }
#endif
  ui.boot_reason = boot_reason_buf[0] ? boot_reason_buf : nullptr;
  ui.boot_reason_until_ms = boot_reason_until_ms;
#if defined(ROVER_SONAR)
  if (ui_note_buf[0] && ui_note_until_ms > now) {
    ui.boot_reason = ui_note_buf;
    ui.boot_reason_until_ms = ui_note_until_ms;
  }
#endif
  if (estop.active()) {
    ui.mode = "E-STOP";
  } else if (battery.critical()) {
    ui.mode = "low batt";
  } else if (ros_state == RosState::kConnected) {
    if (power_menu_open) {
      ui.mode = "Power menu";
    } else if (mode_menu_open && !ui.session_active) {
      ui.mode = "Mode menu";
    } else if (!ui.session_active) {
      ui.mode = "Standby";
    } else {
      constexpr uint32_t CMD_TIMEOUT_MS = 400;
      if (millis() - last_drive_ms > CMD_TIMEOUT_MS) {
        ui.mode = "Explore - waiting...";
      } else {
        ui.mode = "Explore";
      }
    }
  } else {
    ui.mode = "idle";
  }
  display.draw(ui, now);

// ToF re-init deferred-retry removed: soft-reboot leave chips wedged (i2c29=1 but
  // init fails); worker contended I2C with imu_diag. Hard power cycle required.
  // Setup still parks L8 before side enum + one-at-a-time XSHUT.

#if defined(ROVER_PERIPH) && defined(ROVER_VL53L8)
  if (l8_cols_pending) {
    l8_cols_pending = false;
    rover_periph.note_l8_cols(l8_cols_pending_ms, l8_cols_pending_data, 8);
  }
#endif
  // DIAG snapshot from imu_diag_task; emit here so Serial/UDP cannot stall IMU rate.
  if (imu_diag_line_pending) {
    imu_diag_line_pending = false;
#if defined(ROVER_VL53L) || defined(ROVER_VL53L8)
    // Fold tof-task free stack into pan_stk field (min) so telem shows both.
    if (tof_task_handle != nullptr) {
      const uint32_t tof_hwm = uxTaskGetStackHighWaterMark(tof_task_handle);
      if (tof_hwm < imu_diag_line_sample.pan_stack_words ||
          imu_diag_line_sample.pan_stack_words == 0) {
        imu_diag_line_sample.pan_stack_words = tof_hwm;
      }
    }
#endif
    rover_diag_tick(imu_diag_line_sample);
  }
  // One-shot soft-reboot ToF recovery: park L8, retry side begin a few times.
  // Does not run if already OK. Worker task so loop/DIAG stay responsive.
#if defined(ROVER_VL53L)
  {
    static uint8_t soft_tries = 0;
    static uint32_t soft_last_ms = 0;
    if (!side_tof.ok() && !tof_soft_reinit_busy && soft_tries < 5 && now > 10000 &&
        (now - soft_last_ms >= 10000)) {
      soft_last_ms = now;
      soft_tries++;
      tof_soft_reinit_busy = true;
      const uint8_t n = soft_tries;
      xTaskCreatePinnedToCore(
          [](void *param) {
            const uint8_t try_n = static_cast<uint8_t>(reinterpret_cast<uintptr_t>(param));
#if defined(ROVER_MCP_IR)
            mcp_ir.set_vl53l8_lpn(false);
            vTaskDelay(pdMS_TO_TICKS(50));
#endif
            if (side_tof.begin(&mcp_ir)) {
              rover_diag_event("vl53_soft_reinit OK try=%u L=%s R=%s", try_n,
                               side_tof.left_ok() ? "OK" : "--",
                               side_tof.right_ok() ? "OK" : "--");
#if defined(ROVER_VL53L8) && defined(ROVER_MCP_IR)
              if (side_tof.ok()) {
                mcp_ir.set_vl53l8_lpn(true);
                vTaskDelay(pdMS_TO_TICKS(80));
                if (!front_tof.begin()) {
                  mcp_ir.set_vl53l8_lpn(false);
                  rover_diag_event("vl53l8_soft_reinit fail try=%u", try_n);
                } else {
                  rover_diag_event("vl53l8_soft_reinit OK try=%u", try_n);
                }
              }
#endif
            } else {
              rover_diag_event("vl53_soft_reinit fail try=%u", try_n);
            }
            tof_soft_reinit_busy = false;
            vTaskDelete(nullptr);
          },
          "tof_soft", 8192, reinterpret_cast<void *>(static_cast<uintptr_t>(n)), 1, nullptr,
          1);
    }
  }
#endif

  ui.bump = false;
  ui.stall = false;

  uint32_t loop_delay_ms = 20;
  if (pi_session_sub_value && (now - last_drive_ms) < 500) {
    loop_delay_ms = 5;
  } else if (ros_state == RosState::kConnected) {
    loop_delay_ms = 10;
  }
  delay(loop_delay_ms);
#else
  delay(5);
#endif
}
