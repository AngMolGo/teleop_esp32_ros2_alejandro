#include "DFRobot_BNO055.h"
#include "Wire.h"
#include "driver/twai.h"    // ESP32's built-in CAN (TWAI) driver
#include "JoystickHandle.h"
#include "ams_as5048b.h"    // AS5048B magnetic encoder, used as the trigger
#include <Preferences.h>    // saves the trigger calibration to flash

// ── Trigger calibration storage (flash / NVS) ───────────────────────────────
Preferences trigger_prefs;
const char* PREFS_NAMESPACE = "trigger_cal";
const char* PREFS_KEY_RELEASED = "released";
const char* PREFS_KEY_PRESSED  = "pressed";

// ── BNO055 IMU — Wire bus (SDA=8, SCL=9) ────────────────────────────────────
typedef DFRobot_BNO055_IIC    BNO;
BNO   bno(&Wire, 0x28);

// ── AS5048B trigger encoder — shares the BNO055's Wire bus ──────────────────
#define AS5048B_ADDR 0x40
AMS_AS5048B triggerEncoder(AS5048B_ADDR);

// Trigger calibration: raw 14-bit angle (0-16383) at each end of travel.
// These are variables (not fixed constants) so auto-calibration can update
// them while the board is running. The values below are just the
// fallback used if no calibration has been saved yet.
uint16_t TRIGGER_RAW_RELEASED = 6080;  // raw value when fully released -> 0%
uint16_t TRIGGER_RAW_PRESSED  = 8570;  // raw value when fully pressed  -> 100%

// ── Auto-calibration (triple-press gesture) ─────────────────────────────────
// How to use it: hold the trigger still (released) for about half a
// second to "arm" it, then press and release it 3 times, quickly, within
// 2 seconds. The peak of each press is recorded, and the average of the
// 3 peaks becomes the new "pressed" value.
enum CalibState { CALIB_IDLE, CALIB_ARMING, CALIB_ACTIVE };
CalibState calib_state = CALIB_IDLE;

const int16_t  CALIB_MIN_SWING      = 1500;  // how far the reading must move to count as a real press
const int16_t  CALIB_RETURN_BAND    = 100;   // how close to "released" counts as fully let go
const uint32_t CALIB_ARM_STILL_MS   = 500;   // how long to stay still before arming
const uint32_t CALIB_TIMEOUT_MS     = 2000;  // the whole 3-press gesture must finish within this
const uint8_t  CALIB_PRESSES_NEEDED = 3;

uint32_t calib_still_since_ms = 0;
uint16_t calib_arm_ref_raw    = 0;
uint32_t calib_start_ms       = 0;
uint16_t calib_released_ref   = 0;
bool     calib_going_away     = false;
int16_t  calib_extreme_delta  = 0;   // how far the current press has moved from the released ref
uint16_t calib_extreme_raw    = 0;   // raw value at the peak of the current press
int32_t  calib_pressed_sum    = 0;
uint8_t  calib_press_count    = 0;

void resetCalibState() {
  calib_state = CALIB_IDLE;
  calib_press_count = 0;
  calib_pressed_sum = 0;
  calib_going_away = false;
  calib_still_since_ms = 0;
}

// Call this every loop with the latest raw reading. Handles arming and
// counting the 3 presses, and prints progress to Serial. Safe to run all
// the time — normal use almost never holds perfectly still and then does
// exactly 3 clean full presses in a row, so it won't trigger by accident.
void updateAutoCalibration(uint16_t raw) {
  uint32_t now = millis();

  if (calib_state == CALIB_IDLE) {
    // Wait for the reading to hold still, to use as the "released" reference
    if (calib_still_since_ms == 0 || abs((int32_t)raw - (int32_t)calib_arm_ref_raw) > CALIB_RETURN_BAND) {
      calib_arm_ref_raw = raw;
      calib_still_since_ms = now;
    } else if (now - calib_still_since_ms >= CALIB_ARM_STILL_MS) {
      calib_state = CALIB_ARMING;
    }
  }

  if (calib_state == CALIB_ARMING) {
    calib_released_ref = calib_arm_ref_raw;
    calib_start_ms = now;
    calib_press_count = 0;
    calib_pressed_sum = 0;
    calib_going_away = false;
    calib_state = CALIB_ACTIVE;
    Serial.print("Auto-calibration armed. Released ref = ");
    Serial.println(calib_released_ref);
  }

  if (calib_state == CALIB_ACTIVE) {
    if (now - calib_start_ms > CALIB_TIMEOUT_MS) {
      Serial.println("Auto-calibration timed out — hold still and try again.");
      resetCalibState();
      return;
    }

    int16_t delta = (int16_t)raw - (int16_t)calib_released_ref;

    if (!calib_going_away) {
      // Only counts as a real press if the reading moves UP from the
      // released reference (released = low, pressed = high). Any dip
      // the other way (noise, accidental movement) is ignored.
      if (delta > CALIB_MIN_SWING) {
        calib_going_away = true;
        calib_extreme_delta = delta;
        calib_extreme_raw = raw;
      }
    } else {
      // Keep tracking the highest point reached during this press
      if (delta > calib_extreme_delta) {
        calib_extreme_delta = delta;
        calib_extreme_raw = raw;
      }
      if (delta < CALIB_RETURN_BAND) {
        // Back near "released" — one full press-release cycle is done
        calib_pressed_sum += calib_extreme_raw;
        calib_press_count++;
        calib_going_away = false;

        Serial.print("Calibration press ");
        Serial.print(calib_press_count);
        Serial.print("/");
        Serial.print(CALIB_PRESSES_NEEDED);
        Serial.print(" — peak raw: ");
        Serial.println(calib_extreme_raw);

        if (calib_press_count >= CALIB_PRESSES_NEEDED) {
          TRIGGER_RAW_RELEASED = calib_released_ref;
          TRIGGER_RAW_PRESSED  = (uint16_t)(calib_pressed_sum / calib_press_count);

          trigger_prefs.putUShort(PREFS_KEY_RELEASED, TRIGGER_RAW_RELEASED);
          trigger_prefs.putUShort(PREFS_KEY_PRESSED, TRIGGER_RAW_PRESSED);

          Serial.print("Auto-calibration complete (saved to flash). RELEASED=");
          Serial.print(TRIGGER_RAW_RELEASED);
          Serial.print(" PRESSED=");
          Serial.println(TRIGGER_RAW_PRESSED);
          resetCalibState();
        }
      }
    }
  }
}

// ── Joystick — Wire1 bus (SDA=5, SCL=6) ─────────────────────────────────────
#define JOY_SDA 5
#define JOY_SCL 6
JoystickHandle myJoystick(Wire1, JOYSTICK_I2C_ADDR);

// ── CAN pins (SN65HVD230 transceiver) ───────────────────────────────────────
#define CAN_TX_PIN  GPIO_NUM_17
#define CAN_RX_PIN  GPIO_NUM_18

// ── CANSimple message IDs ────────────────────────────────────────────────────
#define NODE_ID       0x08
#define CMD_QUAT_XY   0x00
#define CMD_QUAT_ZW   0x01
#define CAN_ID_JOYSTICK     0x102

// Builds a CANSimple arbitration ID from a node ID and command ID.
inline uint16_t canSimpleID(uint8_t node, uint8_t cmd) {
  return ((uint16_t)node << 5) | (cmd & 0x1F);
}

// Sends 2 floats (8 bytes) in one CAN frame — used for the IMU quaternion,
// split across two messages since a quaternion has 4 floats total.
bool sendQuatFrame(uint8_t cmd_id, float a, float b) {
  twai_message_t msg;
  msg.identifier       = canSimpleID(NODE_ID, cmd_id);
  msg.extd             = 0;
  msg.rtr              = 0;
  msg.data_length_code = 8;
  memcpy(msg.data + 0, &a, 4);
  memcpy(msg.data + 4, &b, 4);
  return (twai_transmit(&msg, pdMS_TO_TICKS(10)) == ESP_OK);
}

// Converts a raw 14-bit encoder angle into a 0-100 trigger percentage,
// using the two calibrated endpoints.
uint8_t triggerPercentFromRaw(uint16_t raw) {
  long span = (long)TRIGGER_RAW_PRESSED - (long)TRIGGER_RAW_RELEASED;
  if (span == 0) return 0;

  // Snap straight to 0 or 100 near each endpoint. This absorbs small
  // sensor noise, so a full press reliably reads exactly 100 (and a full
  // release reads exactly 0) instead of landing at 99 or 1.
  const long PCT_MARGIN_RAW = 150;

  long diff_from_released = (long)raw - (long)TRIGGER_RAW_RELEASED;
  long diff_from_pressed  = (long)raw - (long)TRIGGER_RAW_PRESSED;

  if (abs(diff_from_released) <= PCT_MARGIN_RAW) return 0;
  if (abs(diff_from_pressed)  <= PCT_MARGIN_RAW) return 100;

  // Rounded division for everything in between (not truncated, so the
  // result lands on the nearest percent instead of always rounding down).
  long numerator = diff_from_released * 100;
  long pct = (numerator + (span / 2)) / span;
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;
  return (uint8_t)pct;
}

// Sends the joystick's axes, buttons, and trigger percentage in one CAN frame.
bool sendJoyData(uint8_t trigger_pct) {
  twai_message_t msg;
  msg.identifier       = CAN_ID_JOYSTICK;
  msg.extd             = 0;
  msg.rtr              = 0;
  msg.data_length_code = 8;  // byte 7 carries the trigger percentage
  msg.data[0] = myJoystick.AnalogRead_X();
  msg.data[1] = myJoystick.AnalogRead_Y();
  msg.data[2] = myJoystick.Get_Button_Status(BUTTON_A);
  msg.data[3] = myJoystick.Get_Button_Status(BUTTON_B);
  msg.data[4] = myJoystick.Get_Button_Status(BUTTON_C);
  msg.data[5] = myJoystick.Get_Button_Status(BUTTON_D);
  msg.data[6] = myJoystick.Get_Button_Status(BUTTON_OK);
  msg.data[7] = trigger_pct;
  return (twai_transmit(&msg, pdMS_TO_TICKS(10)) == ESP_OK);
}

void printLastOperateStatus(BNO::eStatus_t eStatus) {
  switch (eStatus) {
    case BNO::eStatusOK:                  Serial.println("everything ok"); break;
    case BNO::eStatusErr:                 Serial.println("unknown error"); break;
    case BNO::eStatusErrDeviceNotDetect:  Serial.println("device not detected"); break;
    case BNO::eStatusErrDeviceReadyTimeOut: Serial.println("device ready time out"); break;
    case BNO::eStatusErrDeviceStatus:     Serial.println("device internal status error"); break;
    default:                              Serial.println("unknown status"); break;
  }
}

// ── Setup ────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  // Load a saved trigger calibration from flash, if there is one —
  // otherwise the defaults above (8980 / 2660) stay in effect.
  trigger_prefs.begin(PREFS_NAMESPACE, false);
  if (trigger_prefs.isKey(PREFS_KEY_RELEASED) && trigger_prefs.isKey(PREFS_KEY_PRESSED)) {
    TRIGGER_RAW_RELEASED = trigger_prefs.getUShort(PREFS_KEY_RELEASED);
    TRIGGER_RAW_PRESSED  = trigger_prefs.getUShort(PREFS_KEY_PRESSED);
    Serial.print("Loaded trigger calibration from flash. RELEASED=");
    Serial.print(TRIGGER_RAW_RELEASED);
    Serial.print(" PRESSED=");
    Serial.println(TRIGGER_RAW_PRESSED);
  } else {
    Serial.println("No saved trigger calibration found — using defaults.");
  }

  // triggerEncoder.begin() calls Wire.begin() with no pins specified
  // internally (the library does this on its own) — called BEFORE our
  // own Wire.begin(8, 9) below, so our pin choice takes effect afterward.
  triggerEncoder.begin();

  Wire.begin(8, 9);
  Wire1.begin(JOY_SDA, JOY_SCL);

  bno.reset();
  while (bno.begin() != BNO::eStatusOK) {
    Serial.println("bno begin failed");
    printLastOperateStatus(bno.lastOperateStatus);
    delay(2000);
  }
  Serial.println("bno begin success");

  // Start the CAN bus at 250 kbps
  twai_general_config_t g_config =
    TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t  t_config = TWAI_TIMING_CONFIG_250KBITS();
  twai_filter_config_t  f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    Serial.println("TWAI driver install failed!");
    while (true) delay(1000);
  }
  if (twai_start() != ESP_OK) {
    Serial.println("TWAI start failed!");
    while (true) delay(1000);
  }
  Serial.println("CAN init OK — 250 kbps, node_id=0x08");
}

// ── Main loop ────────────────────────────────────────────────────────────────
void loop() {
  bool ok = true;

  // Send the IMU orientation, split across two CAN frames (X,Y then Z,W)
  BNO::sQuaAnalog_t quat = bno.getQua();
  ok &= sendQuatFrame(CMD_QUAT_XY, quat.x, quat.y);
  delayMicroseconds(150);
  ok &= sendQuatFrame(CMD_QUAT_ZW, quat.z, quat.w);
  delayMicroseconds(150);

  // Read the trigger and feed it into the auto-calibration state machine
  uint16_t trigger_raw = (uint16_t) triggerEncoder.angleR(U_RAW, true);
  updateAutoCalibration(trigger_raw);
  uint8_t  trigger_pct  = triggerPercentFromRaw(trigger_raw);

  // ---- DEBUG: uncomment this line to print raw + percent together ----
  // Serial.print("raw="); Serial.print(trigger_raw); Serial.print("  pct="); Serial.println(trigger_pct);
  // ----------------------------------------------------------------------

  // Send the joystick + trigger data
  ok &= sendJoyData(trigger_pct);
  delayMicroseconds(150);

  if (!ok) Serial.println("CAN send error");
}