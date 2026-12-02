#include "core/bus_HAL.h"
#include "core/powerSave.h"
#include "hal/device.h"
#include "hal/inputs/touch.h"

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
static constexpr uint16_t GT911_PRODUCT_ID_REG = 0x8140;

static bool sendBoardControllerCommand(uint8_t command) {
    Wire.beginTransmission(BOARD_CTRL_ADDR);
    Wire.write(command);
    return Wire.endTransmission() == 0;
}

static bool i2cDevicePresent(uint8_t address) {
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

static bool gt911Identify() {
    uint8_t id[4] = {};
    if (!gt911Read(GT911_PRODUCT_ID_REG, id, sizeof(id))) return false;
    return id[0] == '9' && id[1] == '1' && id[2] == '1';
}

static bool gt911Wake() {
    // STC8 command 250 wakes the touch controller. GPIO1 is the GT911
    // address strap/reset handshake used by Elecrow's factory example.
    for (uint8_t attempt = 0; attempt < 6; ++attempt) {
        if (i2cDevicePresent(GT911_ADDR) && gt911Identify()) return true;
        if (i2cDevicePresent(BOARD_CTRL_ADDR)) sendBoardControllerCommand(250);
        pinMode(1, OUTPUT);
        digitalWrite(1, LOW);
        delay(120);
        pinMode(1, INPUT);
        delay(100);
    }
    return i2cDevicePresent(GT911_ADDR) && gt911Identify();
}

static DeviceTouch touchConfig() {
    DeviceTouch cfg;
    cfg.pin_sda = 15;
    cfg.pin_scl = 16;
    cfg.pin_irq = 1;
    cfg.i2c_bus = &Wire;
    return cfg;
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
    // The board-specific wake sequence above must run before SensorLib probes
    // the GT911. Use Bruce's supported touch HAL for reporting/applying points.
    if (!hal_touch_init(touchConfig(), GT911_ADDR)) {
        Serial.println("[CrowPanel 4.3] HAL GT911 initialization failed");
    } else {
        Serial.println("[CrowPanel 4.3] HAL GT911 initialized");
    }
    _setBrightness(100);
}

void _setBrightness(uint8_t percent) {
    if (percent > 100) percent = 100;
    const uint8_t command = static_cast<uint8_t>(245 - ((percent * 245U + 50U) / 100U));
    sendBoardControllerCommand(command);
}

void InputHandler() {
    static uint32_t lastPoll = 0;
    if (millis() - lastPoll < 25 && !LongPress) return;
    lastPoll = millis();

    BruceTouchPoint point;
    if (hal_touch_read(touchConfig(), point)) {
        hal_touch_apply(point);
    } else {
        touchPoint.pressed = false;
    }
}

// The board's onboard charge controller is not yet integrated into Bruce's
// battery HAL. Do not expose an unverified battery percentage.
int getBattery() { return 100; }

void powerOff() {}
void checkReboot() {}
