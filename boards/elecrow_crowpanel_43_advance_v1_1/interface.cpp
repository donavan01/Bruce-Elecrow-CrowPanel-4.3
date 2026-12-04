#include "core/bus_HAL.h"
#include "core/powerSave.h"
#include "hal/inputs/touch.h"

#include <Arduino.h>
#include <Wire.h>
#include <interface.h>

// CrowPanel Advance 4.3 V1.1 factory wiring:
//   RGB: 800x480, ST7265
//   GT911: SDA GPIO15, SCL GPIO16, address 0x5D
//   STC8H1K28 board controller: I2C 0x30
//   GPIO1 is TP_INT and is used by Elecrow's recovery pulse; normal touch
//   reporting is polled (the factory LovyanGFX driver sets pin_int = -1).
static constexpr uint8_t BOARD_CTRL_ADDR = 0x30;
static constexpr uint8_t GT911_ADDR = 0x5D;
static constexpr uint16_t GT911_STATUS_REG = 0x814E;
static constexpr uint16_t GT911_POINT1_REG = 0x814F;
static constexpr uint8_t GT911_MAX_POINTS = 5;

static bool sendBoardControllerCommand(uint8_t command) {
    Wire.beginTransmission(BOARD_CTRL_ADDR);
    Wire.write(command);
    return Wire.endTransmission() == 0;
}

static bool i2cDevicePresent(uint8_t address) {
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

static bool gt911Wake() {
    // Elecrow's factory startup sequence: command 250 to the STC controller,
    // pulse TP_INT/GPIO1 low for 120 ms, release it, then retry the GT911.
    for (uint8_t attempt = 0; attempt < 6; ++attempt) {
        if (i2cDevicePresent(GT911_ADDR)) return true;
        if (i2cDevicePresent(BOARD_CTRL_ADDR)) sendBoardControllerCommand(250);
        pinMode(1, OUTPUT);
        digitalWrite(1, LOW);
        delay(120);
        pinMode(1, INPUT);
        delay(100);
    }
    return i2cDevicePresent(GT911_ADDR);
}

static bool gt911ReadRegister(uint16_t reg, uint8_t *data, uint8_t length) {
    Wire.beginTransmission(GT911_ADDR);
    Wire.write(static_cast<uint8_t>(reg >> 8));
    Wire.write(static_cast<uint8_t>(reg & 0xFF));
    if (Wire.endTransmission() != 0) return false;

    const size_t received = Wire.requestFrom(GT911_ADDR, length);
    if (received != length) {
        while (Wire.available()) Wire.read();
        return false;
    }
    for (uint8_t i = 0; i < length; ++i) {
        if (!Wire.available()) return false;
        data[i] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}

static bool gt911WriteRegister(uint16_t reg, uint8_t value) {
    Wire.beginTransmission(GT911_ADDR);
    Wire.write(static_cast<uint8_t>(reg >> 8));
    Wire.write(static_cast<uint8_t>(reg & 0xFF));
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

// Poll the GT911 using Elecrow's factory register sequence:
// read 0x814E, read the coordinate records at 0x814F + (n * 8), THEN
// acknowledge the report by writing zero to 0x814E. The order matters.
static bool gt911ReadTouch(BruceTouchPoint &point, bool &released) {
    released = false;
    uint8_t status = 0;
    if (!gt911ReadRegister(GT911_STATUS_REG, &status, 1)) return false;
    if ((status & 0x80) == 0) return false; // No fresh coordinate report.

    const uint8_t pointCount = status & 0x0F;
    if (pointCount == 0 || pointCount > GT911_MAX_POINTS) {
        gt911WriteRegister(GT911_STATUS_REG, 0);
        released = true;
        return false;
    }

    bool havePoint = false;
    for (uint8_t i = 0; i < pointCount; ++i) {
        uint8_t data[7] = {};
        const uint16_t pointReg = GT911_POINT1_REG + static_cast<uint16_t>(i) * 8U;
        if (!gt911ReadRegister(pointReg, data, sizeof(data))) return false;

        if (i == 0) {
            const uint16_t x = static_cast<uint16_t>(data[1]) |
                               (static_cast<uint16_t>(data[2]) << 8);
            const uint16_t y = static_cast<uint16_t>(data[3]) |
                               (static_cast<uint16_t>(data[4]) << 8);

            // The factory driver uses 0..800 / 0..480 coordinates with
            // offset_rotation=0. This Bruce target is also rotation 0.
            point.x = x > 799 ? 799 : x;
            point.y = y > 479 ? 479 : y;
            point.pressed = true;
            havePoint = true;
        }
    }

    // Match Elecrow's TAMC_GT911 and LovyanGFX implementations: acknowledge
    // only after the coordinate records have been read.
    gt911WriteRegister(GT911_STATUS_REG, 0);
    return havePoint;
}

void _setup_gpio() {
    bruceConfigPins.sys_i2c = {GPIO_NUM_15, GPIO_NUM_16};
    bruceConfigPins.uart_bus = {GPIO_NUM_44, GPIO_NUM_43}; // RX, TX
    bruceConfigPins.gps_bus = {GPIO_NUM_44, GPIO_NUM_43};  // RX, TX
    bruceConfigPins.rotation = 0;

    setSysI2CBus(&Wire);
    Wire.begin(15, 16, 100000);
    delay(20);

    const bool helperReady = i2cDevicePresent(BOARD_CTRL_ADDR);
    const bool touchReady = gt911Wake();

    if (!helperReady) {
        Serial.println("[CrowPanel 4.3] STC board controller not detected at 0x30");
    }
    if (!touchReady) {
        Serial.println("[CrowPanel 4.3] GT911 did not respond at 0x5D");
    } else {
        Serial.println("[CrowPanel 4.3] GT911 responding at 0x5D");
    }

    // STC8H1K28 command 0 = maximum LCD backlight.
    sendBoardControllerCommand(0);
    delay(20);
}

void _post_setup_gpio() {
    // Touch is polled directly using the same GT911 register/report sequence
    // as Elecrow's factory driver. GPIO1 is not configured as a touch IRQ.
    _setBrightness(100);
}

void _setBrightness(uint8_t percent) {
    if (percent > 100) percent = 100;
    const uint8_t command = static_cast<uint8_t>(245 - ((percent * 245U + 50U) / 100U));
    sendBoardControllerCommand(command);
}

void InputHandler() {
    static uint32_t lastPoll = 0;
    static bool touchDown = false;
    if (millis() - lastPoll < 25 && !LongPress) return;
    lastPoll = millis();

    BruceTouchPoint point;
    bool released = false;
    if (gt911ReadTouch(point, released)) {
        // GT911 can publish several coordinate reports while a finger remains
        // down. Bruce's menu input is click-based, so emit only the down edge.
        if (!touchDown) hal_touch_apply(point);
        touchDown = true;
    } else if (released) {
        touchDown = false;
        touchPoint.pressed = false;
    }
}

// The board's onboard charge controller is not yet integrated into Bruce's
// battery HAL. Do not expose an unverified battery percentage.
int getBattery() { return 100; }

void powerOff() {}
void checkReboot() {}
