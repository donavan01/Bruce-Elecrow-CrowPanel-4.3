#include "core/bus_HAL.h"
#include "core/powerSave.h"
#include "hal/device.h"

#include <Arduino.h>
#include <Wire.h>
#include <interface.h>

// CrowPanel Advance 4.3 V1.1:
//   GT911 SDA = GPIO15, SCL = GPIO16, address = 0x5D
//   GT911 INT/address strap = GPIO1
//   STC8H1K28 board controller = I2C 0x30
// The STC controller wakes/resets the GT911 and controls LCD backlight.
//
// Use the same direct GT911 register path as the working SquachWatch
// CrowPanel port. SensorLib's generic GT911 begin/reset path does not model
// this board's STC-controlled reset line.
static constexpr uint8_t BOARD_CTRL_ADDR = 0x30;
static constexpr uint8_t GT911_ADDR = 0x5D;
static constexpr int8_t GT911_INT_GPIO = 1;
static constexpr uint16_t GT911_PRODUCT_ID_REG = 0x8140;
static constexpr uint16_t GT911_STATUS_REG = 0x814E;
static constexpr uint16_t GT911_POINT1_REG = 0x814F;

static bool sendBoardControllerCommand(uint8_t command) {
    Wire.beginTransmission(BOARD_CTRL_ADDR);
    Wire.write(command);
    return Wire.endTransmission() == 0;
}

static bool i2cDevicePresent(uint8_t address) {
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

// GT911 register reads require a repeated START between register address
// and data read. The register address is sent high byte first.
static bool gt911Read(uint16_t reg, uint8_t *data, size_t length) {
    Wire.beginTransmission(GT911_ADDR);
    Wire.write(static_cast<uint8_t>(reg >> 8));
    Wire.write(static_cast<uint8_t>(reg & 0xFF));
    if (Wire.endTransmission(false) != 0) return false;
    const size_t received = Wire.requestFrom(static_cast<int>(GT911_ADDR), static_cast<int>(length));
    if (received != length) {
        while (Wire.available()) Wire.read();
        return false;
    }
    for (size_t i = 0; i < length; ++i) data[i] = Wire.read();
    return true;
}

static bool gt911Write(uint16_t reg, uint8_t value) {
    Wire.beginTransmission(GT911_ADDR);
    Wire.write(static_cast<uint8_t>(reg >> 8));
    Wire.write(static_cast<uint8_t>(reg & 0xFF));
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

static bool gt911Identify() {
    uint8_t id[4] = {};
    if (!gt911Read(GT911_PRODUCT_ID_REG, id, sizeof(id))) return false;
    return id[0] == '9' && id[1] == '1' && id[2] == '1';
}

static bool gt911Wake() {
    // The helper MCU must be asked to wake the digitizer. Holding INT low
    // while it is released selects the GT911's 0x5D I2C address.
    for (uint8_t attempt = 0; attempt < 6; ++attempt) {
        if (i2cDevicePresent(GT911_ADDR) && gt911Identify()) return true;

        const bool helperReady = i2cDevicePresent(BOARD_CTRL_ADDR);
        if (helperReady) sendBoardControllerCommand(250);

        pinMode(GT911_INT_GPIO, OUTPUT);
        digitalWrite(GT911_INT_GPIO, LOW);
        delay(120);
        pinMode(GT911_INT_GPIO, INPUT);
        delay(100);
    }
    return i2cDevicePresent(GT911_ADDR) && gt911Identify();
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
        Serial.println("[CrowPanel 4.3] GT911 did not identify at 0x5D");
    } else {
        Serial.println("[CrowPanel 4.3] GT911 identified at 0x5D (direct I2C)");
    }

    // STC8H1K28 command 0 = maximum LCD backlight.
    sendBoardControllerCommand(0);
    delay(20);
}

void _post_setup_gpio() {
    _setBrightness(100);
}

void _setBrightness(uint8_t percent) {
    if (percent > 100) percent = 100;
    const uint8_t command = static_cast<uint8_t>(245 - ((percent * 245U + 50U) / 100U));
    sendBoardControllerCommand(command);
}

void InputHandler() {
    static uint32_t lastPoll = 0;
    static uint32_t lastDiagnostic = 0;
    if (millis() - lastPoll < 25 && !LongPress) return;
    lastPoll = millis();

    uint8_t status = 0;
    if (!gt911Read(GT911_STATUS_REG, &status, 1)) {
        if (millis() - lastDiagnostic > 5000) {
            Serial.println("[CrowPanel 4.3] GT911 status read failed");
            lastDiagnostic = millis();
        }
        return;
    }

    // Bit 7 means a fresh coordinate report is ready. The controller only
    // asserts it for new samples, so always clear the status after reading.
    if (!(status & 0x80)) return;

    const uint8_t contacts = status & 0x0F;
    if (contacts == 0) {
        gt911Write(GT911_STATUS_REG, 0);
        return;
    }

    uint8_t point[8] = {};
    if (!gt911Read(GT911_POINT1_REG, point, sizeof(point))) {
        gt911Write(GT911_STATUS_REG, 0);
        return;
    }

    const uint16_t x = static_cast<uint16_t>(point[1] | (point[2] << 8));
    const uint16_t y = static_cast<uint16_t>(point[3] | (point[4] << 8));
    gt911Write(GT911_STATUS_REG, 0);

    // GT911 reports native panel coordinates (800x480) on this board.
    if (x >= 800 || y >= 480) {
        if (millis() - lastDiagnostic > 5000) {
            Serial.printf("[CrowPanel 4.3] GT911 out-of-range point: %u,%u\n", x, y);
            lastDiagnostic = millis();
        }
        return;
    }

    BruceTouchPoint touchPoint;
    touchPoint.x = x;
    touchPoint.y = y;
    touchPoint.pressed = true;
    hal_touch_apply(touchPoint);
}

// The board's onboard charge controller is not yet integrated into Bruce's
// battery HAL. Do not expose an unverified battery percentage.
int getBattery() { return 100; }

void powerOff() {}
void checkReboot() {}
