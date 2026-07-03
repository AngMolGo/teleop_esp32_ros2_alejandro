#include "JoystickHandle.h"

JoystickHandle::JoystickHandle(TwoWire &wirePort, uint8_t addr)
{
    _wire = &wirePort;
    BOARD_ADDR = addr;
    // Do NOT call Wire.begin() here — caller does it with the right pins
}

boolean JoystickHandle::WireWriteByte(uint8_t val)
{
    _wire->beginTransmission(BOARD_ADDR);
    _wire->write(val);
    return (_wire->endTransmission() == 0);
}

boolean JoystickHandle::WireWriteDataArray(uint8_t reg, uint8_t *val, unsigned int len)
{
    _wire->beginTransmission(BOARD_ADDR);
    _wire->write(reg);
    for (unsigned int i = 0; i < len; i++) {
        _wire->write(val[i]);
    }
    return (_wire->endTransmission() == 0);
}

int JoystickHandle::WireReadDataArray(uint8_t reg, uint8_t *val, unsigned int len)
{
    if (!WireWriteByte(reg)) return -1;
    _wire->requestFrom(BOARD_ADDR, len);
    unsigned char i = 0;
    while (_wire->available()) {
        if (i >= len) return -1;
        val[i++] = _wire->read();
    }
    return i;
}

uint8_t JoystickHandle::ReadByte(uint8_t reg)
{
    byte d[1];
    WireReadDataArray(reg, d, 1);
    return d[0];
}

uint8_t JoystickHandle::AnalogRead_X(void)
{
    Left_x = ReadByte(JOYSTICK_LEFT_X_REG);
    return Left_x;
}

uint8_t JoystickHandle::AnalogRead_Y(void)
{
    Left_y = ReadByte(JOYSTICK_LEFT_Y_REG);
    return Left_y;
}

uint8_t JoystickHandle::Get_Button_Status(uint8_t button)
{
    switch (button) {
        case 0: return ReadByte(BUTTON_A_REG);
        case 1: return ReadByte(BUTTON_B_REG);
        case 2: return ReadByte(BUTTON_C_REG);
        case 3: return ReadByte(BUTTON_D_REG);
        case 4: return ReadByte(BUTTON_OK_REG);
        default: return 0xff;
    }
}

boolean JoystickHandle::ButtonPressed(uint8_t button)
{
    uint8_t s = Get_Button_Status(button);
    return (s != NONE_PRESS && s != 0xff);
}

boolean JoystickHandle::ButtonReleased(uint8_t button)
{
    return (Get_Button_Status(button) == NONE_PRESS);
}

JoystickHandle::~JoystickHandle() {}
