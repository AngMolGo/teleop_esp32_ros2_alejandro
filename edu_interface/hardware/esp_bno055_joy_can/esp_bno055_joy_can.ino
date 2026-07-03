#include "DFRobot_BNO055.h"
#include "Wire.h"
#include "driver/twai.h"   // ESP32 built-in CAN (TWAI) driver
#include "JoystickHandle.h"

// ── BNO055 — Wire (SDA=8, SCL=9) ─────────────────────────────────────────────
typedef DFRobot_BNO055_IIC    BNO;
BNO   bno(&Wire, 0x28);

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

bool sendJoyData() {
  twai_message_t msg;
  msg.identifier       = CAN_ID_JOYSTICK;
  msg.extd             = 0;
  msg.rtr              = 0;
  msg.data_length_code = 7;
  msg.data[0] = myJoystick.AnalogRead_X();
  msg.data[1] = myJoystick.AnalogRead_Y();
  msg.data[2] = myJoystick.Get_Button_Status(BUTTON_A);
  msg.data[3] = myJoystick.Get_Button_Status(BUTTON_B);
  msg.data[4] = myJoystick.Get_Button_Status(BUTTON_C);
  msg.data[5] = myJoystick.Get_Button_Status(BUTTON_D);
  msg.data[6] = myJoystick.Get_Button_Status(BUTTON_OK);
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

  ok &= sendJoyData();
  delayMicroseconds(150);

  if (!ok) Serial.println("CAN send error");
}