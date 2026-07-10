#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GPS.h>
#include <Adafruit_BNO08x.h>
#include <Adafruit_INA219.h>

// I2C Addresses
#define TCA9548A_ADDR 0x70
#define AS5600_ADDR   0x36

// Multiplexer Channels (SparkFun Qwiic Mux BOB-16784 / TCA9548A)
#define MUX_CHAN_BNO085      0  // BNO085 IMU
#define MUX_CHAN_SAIL        1  // Sail AS5600
#define MUX_CHAN_RUDDER      2  // Rudder AS5600
#define MUX_CHAN_WIND        3  // Wind vane AS5600
#define MUX_CHAN_INA219_PWR  4  // 6.6V Power circuit INA219

class SensorManager {
public:
    SensorManager();

    // Setup hardware
    bool begin();

    // Call this as fast as possible in the main loop!
    // It parses GPS bytes and reads the IMU
    void update();

    // Calibration
    void setRudderOffset(float offsetDeg);
    void setSailOffset(float offsetDeg);
    void setWindOffset(float offsetDeg);

    // Data Getters - Angles
    float getRudderAngle();
    float getSailAngle();
    float getWindAngle();
    
    // Data Getters - GPS / Compass
    float getLatitude();
    float getLongitude();
    float getHeading(); // 0-360 degrees (True North if GPS fix, Magnetic otherwise)
    bool  hasGPSFix();
    uint8_t getSatelliteCount();
    
    // Data Getters - Power
    float getBatteryServoVoltage();  // Servo battery voltage (6.6V nominal)
    float getBatteryLogicVoltage();  // Logic battery voltage (3.7V nominal)
    float getServoCurrent();         // Servo current draw (mA)
    float getLogicCurrent();         // Logic current draw (mA)

private:
    // Internal Hardware Objects
    Adafruit_GPS _gps;
    Adafruit_BNO08x _bno08x;
    Adafruit_INA219 _ina219_servo;   // Servo battery monitor (0x41 - A0 bridged)
    Adafruit_INA219 _ina219_logic;   // Logic battery monitor (0x40 - default)

    // Data Storage
    float _currentHeading;
    float _rudderOffset;
    float _sailOffset;
    float _windOffset;
    
    // Multiplexer Helper
    void tcaSelect(uint8_t channel);
    float readAS5600();
    float normalizeAngle(float angle);
};

#endif
