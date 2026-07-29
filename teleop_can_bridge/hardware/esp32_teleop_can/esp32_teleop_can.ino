#include "DFRobot_BNO055.h"
#include "Wire.h"
#include "driver/twai.h"   
#include "JoystickHandle.h"
#include "ams_as5048b.h"   
#include <Preferences.h>

// ── Non-volatile storage for the trigger calibration ────────────────────────
Preferences trigger_prefs;
const char* PREFS_NAMESPACE = "trigger_cal";
const char* PREFS_KEY_RELEASED = "released";
const char* PREFS_KEY_PRESSED  = "pressed";

// ── BNO055 — Wire (SDA=8, SCL=9) ─────────────────────────────────────────────
typedef DFRobot_BNO055_IIC    BNO;
BNO   bno(&Wire, 0x28);

// ── AS5048B trigger encoder — SHARES the BNO055's Wire bus (SDA=8, SCL=9) ───
#define AS5048B_ADDR 0x40
AMS_AS5048B triggerEncoder(AS5048B_ADDR);

// Calibration: raw 14-bit angle (0-16383) at each end of travel.
// These are now MUTABLE (not #define) so auto-calibration can update them
// at runtime. The values below are just the fallback/last-known-good
// starting point.
uint16_t TRIGGER_RAW_RELEASED = 8980;  // raw angle when fully released -> 0%
uint16_t TRIGGER_RAW_PRESSED  = 2660;  // raw angle when fully pressed  -> 100%

// ── Auto-calibration (triple-press gesture) ─────────────────────────────────
// Usage: hold the trigger still (released) for ~500ms to "arm" it, then
// press-and-release it 3 times within a few seconds. The peak of each press
// is recorded; on the 3rd completed press, TRIGGER_RAW_RELEASED/PRESSED are
// updated to the observed still-point and the average peak.
enum CalibState { CALIB_IDLE, CALIB_ARMING, CALIB_ACTIVE };
CalibState calib_state = CALIB_IDLE;

const int16_t  CALIB_MIN_SWING      = 1500;  // raw counts — minimum press depth to count as real (filters noise)
const int16_t  CALIB_RETURN_BAND    = 100;   // raw counts — how close to "released" counts as fully let go
const uint32_t CALIB_ARM_STILL_MS   = 500;   // must stay still this long before arming
const uint32_t CALIB_TIMEOUT_MS     = 2000;  // whole 3-press gesture must finish within this
const uint8_t  CALIB_PRESSES_NEEDED = 3;

uint32_t calib_still_since_ms = 0;
uint16_t calib_arm_ref_raw    = 0;
uint32_t calib_start_ms       = 0;
uint16_t calib_released_ref   = 0;
bool     calib_going_away     = false;
int16_t  calib_extreme_delta  = 0;   // signed distance from released_ref at the current press's peak
uint16_t calib_extreme_raw    = 0;
int32_t  calib_pressed_sum    = 0;
uint8_t  calib_press_count    = 0;

void resetCalibState() {
  calib_state = CALIB_IDLE;
  calib_press_count = 0;
  calib_pressed_sum = 0;
  calib_going_away = false;
  calib_still_since_ms = 0;
}

// Call every loop iteration with the latest raw reading. Runs the arming +
// 3-press detection; prints progress/results to Serial. Safe to leave
// running continuously — normal teleoperation essentially never holds
// perfectly still and then does exactly 3 clean full-depth presses in a row,
// so accidental triggering during real use is unlikely in practice.
void updateAutoCalibration(uint16_t raw) {
  uint32_t now = millis();

  if (calib_state == CALIB_IDLE) {
    // Look for stillness to arm — track how long the reading has stayed
    // within CALIB_RETURN_BAND of a reference sample.
    if (calib_still_since_ms == 0 || abs((int32_t)raw - (int32_t)calib_arm_ref_raw) > CALIB_RETURN_BAND) {
      calib_arm_ref_raw = raw;
      calib_still_since_ms = now;
    } else if (now - calib_still_since_ms >= CALIB_ARM_STILL_MS) {
      calib_state = CALIB_ARMING; // transitional — immediately promoted below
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
      // Only counts as the start of a real press if the reading moves
      // UP from the released reference (released = lower raw value,
      // pressed = higher raw value). A dip below the reference (noise,
      // or accidental movement the other way) is ignored entirely.
      if (delta > CALIB_MIN_SWING) {
        calib_going_away = true;
        calib_extreme_delta = delta;
        calib_extreme_raw = raw;
      }
    } else {
      if (delta > calib_extreme_delta) {
        calib_extreme_delta = delta;
        calib_extreme_raw = raw;
      }
      if (delta < CALIB_RETURN_BAND) {
        // one full press-release cycle completed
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

// ── Joystick — Wire1 (SDA=6, SCL=6) ──────────────────────────────────────────
#define JOY_SDA 5
#define JOY_SCL 6
JoystickHandle myJoystick(Wire1, JOYSTICK_I2C_ADDR);

// ── CAN / TWAI pins (SN65HVD230) ─────────────────────────────────────────────
#define CAN_TX_PIN  GPIO_NUM_17
#define CAN_RX_PIN  GPIO_NUM_18

// ── CANSimple IDs ─────────────────────────────────────────────────────────────
#define NODE_ID       0x08
#define CMD_QUAT_XY   0x00
#define CMD_QUAT_ZW   0x01
#define CAN_ID_JOYSTICK     0x102   



inline uint16_t canSimpleID(uint8_t node, uint8_t cmd) {
  return ((uint16_t)node << 5) | (cmd & 0x1F);
}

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

// Maps a raw 14-bit encoder angle to a 0-100 trigger percentage, using the
// two calibrated endpoints. Clamps to [0,100] so out-of-range readings
// (noise, or the trigger resting slightly past an endpoint) saturate instead
// of wrapping or going negative.
uint8_t triggerPercentFromRaw(uint16_t raw) {
  long span = (long)TRIGGER_RAW_PRESSED - (long)TRIGGER_RAW_RELEASED;
  if (span == 0) return 0;

  // Small margin (raw counts) near each endpoint that snaps straight to
  // 0/100 — absorbs sensor noise so a full press reliably reads 100 (and
  // full release reliably reads 0) instead of landing at 99/1 just short
  // of the endpoint due to noise or a truncated division.
  const long PCT_MARGIN_RAW = 150;

  long diff_from_released = (long)raw - (long)TRIGGER_RAW_RELEASED;
  long diff_from_pressed  = (long)raw - (long)TRIGGER_RAW_PRESSED;

  if (abs(diff_from_released) <= PCT_MARGIN_RAW) return 0;
  if (abs(diff_from_pressed)  <= PCT_MARGIN_RAW) return 100;

  // Rounded (not truncated) division for everything strictly in between.
  long numerator = diff_from_released * 100;
  long pct = (numerator + (span / 2)) / span;
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;
  return (uint8_t)pct;
}

bool sendJoyData(uint8_t trigger_pct) {
  twai_message_t msg;
  msg.identifier       = CAN_ID_JOYSTICK;
  msg.extd             = 0;
  msg.rtr              = 0;
  msg.data_length_code = 8;  // was 7 — byte 7 now carries the trigger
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

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  // Load saved trigger calibration from flash, if it exists — otherwise
  // the fallback defaults above (8980 / 2660) stay in effect.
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

  // triggerEncoder.begin() calls Wire.begin() internally (no pins) since the
  // library defines USE_WIREBEGIN_ENABLED — called BEFORE our explicit
  // Wire.begin(8, 9) below, so the real pin assignment (shared with the
  // BNO055) wins and takes effect afterward.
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

  // TWAI (CAN) init — 250 kbps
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

// ── Main loop ─────────────────────────────────────────────────────────────────
void loop() {
  bool ok = true;


  BNO::sQuaAnalog_t quat = bno.getQua();
  ok &= sendQuatFrame(CMD_QUAT_XY, quat.x, quat.y);
  delayMicroseconds(150);
  ok &= sendQuatFrame(CMD_QUAT_ZW, quat.z, quat.w);
  delayMicroseconds(150);

  uint16_t trigger_raw = (uint16_t) triggerEncoder.angleR(U_RAW, true);

  updateAutoCalibration(trigger_raw);

  uint8_t  trigger_pct  = triggerPercentFromRaw(trigger_raw);

  // ---- DEBUG: uncomment this single block to see raw + percent together ----
  // Serial.print("raw="); Serial.print(trigger_raw); Serial.print("  pct="); Serial.println(trigger_pct);
  // ---------------------------------------------------------------------------

  ok &= sendJoyData(trigger_pct);
  delayMicroseconds(150);

  if (!ok) Serial.println("CAN send error");
}