#include "Sensors.h"

// Initialize GPS on UART (Serial1 - TX/RX pins)
SensorManager::SensorManager() : 
    _gps(&Serial1),
    _ina219_servo(0x41),  // Power circuit INA219 at 0x41 (A0 bridged) - on MUX channel 4
    _ina219_logic(0x40)   // Logic battery INA219 at 0x40 (default) - on Featherwing, direct I2C
{
    _rudderOffset = 0.0;
    _sailOffset = 0.0;
    _windOffset = 0.0;
    _currentHeading = 0.0;
}

bool SensorManager::begin() {
    // NOTE: Wire.begin() is called in main.cpp, not here
    
    Serial.println("Initializing GPS...");
    // 1. Initialize GPS on UART Serial1 (PA1616S TX -> Metro RX, PA1616S RX -> Metro TX)
    Serial1.begin(9600);
    _gps.begin(9600);
    _gps.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
    _gps.sendCommand(PMTK_SET_NMEA_UPDATE_10HZ);
    Serial.println("  GPS initialized on Serial1 (9600 baud)");
    
    Serial.println("Initializing BNO085 IMU...");
    
    // 2. Initialize BNO085 - on MUX channel 0
    tcaSelect(MUX_CHAN_BNO085);
    delay(250);
    Wire.beginTransmission(0x4A);
    Wire.endTransmission();
    delay(50);
    if (!_bno08x.begin_I2C(0x4A)) {
        Serial.println("  Error: BNO085 initialization failed!");
        Serial.println("  Check wiring, power, and MUX channel 0");
        return false;
    }
    
    Serial.println("  BNO085 initialized on MUX channel 0!");
    
    // Enable rotation vector
    if (!_bno08x.enableReport(SH2_ARVR_STABILIZED_RV, 50000)) {
        Serial.println("  Warning: Could not enable Rotation Vector");
    }
    
    // 3. Initialize INA219 Battery Monitors
    Serial.println("Initializing INA219 battery monitors...");
    
    // Logic battery monitor (0x40) - FeatherWing, direct on I2C bus (no MUX)
    // Initialize this FIRST since it's always visible regardless of MUX state
    tcaSelect(255); // Deselect all MUX channels
    delay(50);
    if (!_ina219_logic.begin()) {
        Serial.println("  Warning: INA219 (logic) not found at 0x40");
        Serial.println("  Check FeatherWing seating and I2C address jumper (A0/A1 open)");
    } else {
        Serial.println("  INA219 (logic) initialized at 0x40 (direct I2C)");
    }

    // Power circuit monitor (0x41) - on MUX channel 4
    // Initialize AFTER logic monitor, with explicit channel select and delay
    tcaSelect(MUX_CHAN_INA219_PWR);
    delay(50);
    if (!_ina219_servo.begin()) {
        Serial.println("  Warning: INA219 (power circuit) not found at 0x41 on MUX ch4");
        Serial.println("  Check I2C address jumpers (A0 bridged) and MUX wiring");
    } else {
        Serial.println("  INA219 (power circuit) initialized at 0x41 on MUX channel 4");
    }

    Serial.println("Sensor initialization complete!");
    return true;
}

void SensorManager::update() {
    // 1. GPS Housekeeping
    _gps.read(); // Read new bytes
    if (_gps.newNMEAreceived()) {
        _gps.parse(_gps.lastNMEA());
    }

    // 2. Compass Housekeeping - BNO085 on MUX channel 0
    tcaSelect(MUX_CHAN_BNO085);
    sh2_SensorValue_t sensorValue;
    if (_bno08x.getSensorEvent(&sensorValue)) {
        // Check if it's the rotation vector we asked for
        if (sensorValue.sensorId == SH2_ARVR_STABILIZED_RV) {
            // Convert Quaternion to Heading (Yaw)
            float r = sensorValue.un.arvrStabilizedRV.real;
            float i = sensorValue.un.arvrStabilizedRV.i;
            float j = sensorValue.un.arvrStabilizedRV.j;
            float k = sensorValue.un.arvrStabilizedRV.k;

            // Standard conversion from Quaternion to Euler Yaw
            float siny_cosp = 2 * (r * k + i * j);
            float cosy_cosp = 1 - 2 * (j * j + k * k);
            float yaw = atan2(siny_cosp, cosy_cosp);

            // Convert radians to degrees (0-360)
            float heading = yaw * 180.0 / PI;
            if (heading < 0) heading += 360.0;
            
            _currentHeading = heading;
        }
    }
}

// --- Getters ---

float SensorManager::getLatitude() { return _gps.latitudeDegrees; }
float SensorManager::getLongitude() { return _gps.longitudeDegrees; }
bool  SensorManager::hasGPSFix() { return _gps.fix; }
float SensorManager::getHeading() { return _currentHeading; }

uint8_t SensorManager::getSatelliteCount() {
    return _gps.satellites;
}

// --- Battery Monitoring ---

float SensorManager::getBatteryServoVoltage() {
    // Power circuit INA219 is on MUX channel 4
    tcaSelect(MUX_CHAN_INA219_PWR);
    return _ina219_servo.getBusVoltage_V();
}

float SensorManager::getBatteryLogicVoltage() {
    // Read bus voltage from logic battery INA219
    // Returns voltage in volts (e.g., 3.84)
    return _ina219_logic.getBusVoltage_V();
}

float SensorManager::getServoCurrent() {
    // Power circuit INA219 is on MUX channel 4
    tcaSelect(MUX_CHAN_INA219_PWR);
    return _ina219_servo.getCurrent_mA();
}

float SensorManager::getLogicCurrent() {
    // Optional: Get current draw in mA
    return _ina219_logic.getCurrent_mA();
}

// --- Hardware Helpers (Multiplexer & AS5600) ---

void SensorManager::tcaSelect(uint8_t channel) {
    Wire.beginTransmission(TCA9548A_ADDR);
    if (channel > 7) {
        Wire.write(0x00); // Deselect all channels
    } else {
        Wire.write(1 << channel);
    }
    Wire.endTransmission();
}

float SensorManager::readAS5600() {
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(0x0C); 
    Wire.endTransmission();
    Wire.requestFrom(AS5600_ADDR, 2);
    
    if (Wire.available() != 2) return -1.0; 
    uint16_t highByte = Wire.read();
    uint16_t lowByte = Wire.read();
    return ((float)((highByte << 8) | lowByte) * 360.0 / 4096.0);
}

float SensorManager::normalizeAngle(float angle) {
    while (angle < 0) angle += 360.0;
    while (angle >= 360.0) angle -= 360.0;
    return angle;
}

void SensorManager::setRudderOffset(float offsetDeg) { _rudderOffset = offsetDeg; }
void SensorManager::setSailOffset(float offsetDeg)   { _sailOffset = offsetDeg; }
void SensorManager::setWindOffset(float offsetDeg)   { _windOffset = offsetDeg; }

float SensorManager::getRudderAngle() {
    tcaSelect(MUX_CHAN_RUDDER);
    float val = readAS5600();
    return (val < 0) ? -999 : normalizeAngle(val - _rudderOffset);
}

float SensorManager::getSailAngle() {
    tcaSelect(MUX_CHAN_SAIL);
    float val = readAS5600();
    return (val < 0) ? -999 : normalizeAngle(val - _sailOffset);
}

float SensorManager::getWindAngle() {
    tcaSelect(MUX_CHAN_WIND);
    float val = readAS5600();
    return (val < 0) ? -999 : normalizeAngle(val - _windOffset);
}