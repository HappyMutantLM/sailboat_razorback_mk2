#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "Protocol.h"
#include "Sensors.h"
#include "Actuators.h"
#include "Navigation.h"
#include "Comms.h"

// ========================================
//   AUTONOMOUS SAILBOAT - RAZORBACK MK.2
//   "Engage!" - Picard
// ========================================

// NeoPixel Configuration
#define NEOPIXEL_PIN 12
#define NEOPIXEL_COUNT 5
Adafruit_NeoPixel pixels(NEOPIXEL_COUNT, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

// System Objects
SensorManager sensors;
ActuatorManager actuators;
Navigator navigator;
CommsManager comms;

// Timing
unsigned long lastTelemetry = 0;
unsigned long lastStatus = 0;
unsigned long lastSensorUpdate = 0;
unsigned long lastNavUpdate = 0;
unsigned long lastNeoPixelUpdate = 0;

const unsigned long TELEMETRY_INTERVAL = 1000;   // 1 Hz
const unsigned long STATUS_INTERVAL = 5000;      // 0.2 Hz (every 5 seconds)
const unsigned long SENSOR_INTERVAL = 50;        // 20 Hz
const unsigned long NAV_INTERVAL = 100;          // 10 Hz
const unsigned long NEOPIXEL_INTERVAL = 100;     // 10 Hz

// NeoPixel Colors (dimmed for power savings)
#define COLOR_OFF      pixels.Color(0, 0, 0)
#define COLOR_RED      pixels.Color(64, 0, 0)
#define COLOR_GREEN    pixels.Color(0, 64, 0)
#define COLOR_BLUE     pixels.Color(0, 0, 64)
#define COLOR_YELLOW   pixels.Color(64, 64, 0)
#define COLOR_CYAN     pixels.Color(0, 64, 64)
#define COLOR_MAGENTA  pixels.Color(64, 0, 64)
#define COLOR_ORANGE   pixels.Color(64, 32, 0)

// System Status
bool radioConnected = false;
unsigned long lastRadioRx = 0;
const unsigned long RADIO_TIMEOUT = 5000; // 5 seconds

// Function declarations
void updateNeoPixels(unsigned long currentMillis);
void printTelemetry(const TelemetryPacket& telem);
void printStatus(const StatusPacket& status);

void setup() {
    Serial.begin(115200);
    delay(2000);
    
    Serial.println("\n");
    Serial.println("========================================");
    Serial.println("    RAZORBACK MK.2 AUTONOMOUS SAILBOAT");
    Serial.println("    Firmware v2.2 - Feather M4 / SparkFun MUX");
    Serial.println("    \"Make it so.\" - Picard");
    Serial.println("========================================");
    Serial.println();
    
    // DEBUG: Print actual struct sizes
    Serial.println("--- STRUCT SIZE DIAGNOSTICS ---");
    Serial.print("ControlPacket:    "); Serial.print(sizeof(ControlPacket)); Serial.println(" bytes");
    Serial.print("TelemetryPacket:  "); Serial.print(sizeof(TelemetryPacket)); Serial.println(" bytes");
    Serial.print("WaypointPacket:   "); Serial.print(sizeof(WaypointPacket)); Serial.println(" bytes");
    Serial.print("ModeChangePacket: "); Serial.print(sizeof(ModeChangePacket)); Serial.println(" bytes");
    Serial.print("StatusPacket:     "); Serial.print(sizeof(StatusPacket)); Serial.println(" bytes");
    Serial.println();
    
    // ===== NEOPIXELS =====
    Serial.println("--- Initializing NeoPixels ---");
    pixels.begin();
    pixels.setBrightness(50); // 20% brightness
    pixels.clear();
    pixels.show();
    
    // Startup animation
    for(int i = 0; i < NEOPIXEL_COUNT; i++) {
        pixels.setPixelColor(i, COLOR_BLUE);
        pixels.show();
        delay(150);
    }
    delay(300);
    pixels.clear();
    pixels.show();
    
    Serial.println("[✓] NeoPixels initialized (Pin 12)");
    
// ===== SPI & I2C BUS =====
    SPI.begin();
    Serial.println("[✓] SPI Bus initialized");
    Wire.begin();
    Wire.setClock(100000);  // 100kHz for reliability with long wires
    Serial.println("[✓] I2C Bus initialized (100kHz)");
    Serial.flush();
    delay(100);
 // ===== SENSORS =====
    Serial.println("\n--- Initializing Sensors ---");
    Serial.flush();
    delay(100);
    
    if (sensors.begin()) {
        Serial.println("[✓] GPS initialized");
        Serial.println("[✓] BNO085 IMU initialized");
        Serial.println("[✓] AS5600 angle sensors ready");
        Serial.println("[✓] INA219 battery monitors initialized");
    } else {
        Serial.println("[✗] SENSOR INIT FAILED!");
        Serial.println("    Check I2C connections");
        // Flash red LEDs to indicate error
        while(1) {
            for(int i = 0; i < NEOPIXEL_COUNT; i++) {
                pixels.setPixelColor(i, COLOR_RED);
            }
            pixels.show();
            delay(500);
            pixels.clear();
            pixels.show();
            delay(500);
        }
    }
     
// ===== COMMUNICATIONS =====
    Serial.println("\n--- Initializing Communications ---");
    if (comms.begin()) {
        Serial.println("[✓] LoRa Radio initialized (915 MHz)");
        radioConnected = true;
    } else {
        Serial.println("[✗] LORA INIT FAILED!");
        Serial.println("    Check wiring - continuing without radio");
        radioConnected = false;
    }   

    // ===== ACTUATORS =====
    Serial.println("\n--- Initializing Actuators ---");
    actuators.begin();
    Serial.println("[✓] PCA9685 Servo Driver ready");
    Serial.println("[✓] Servos at safe start positions");
    
    // ===== NAVIGATION =====
    Serial.println("\n--- Initializing Navigation ---");
    navigator.setMode(MODE_MANUAL);
    Serial.println("[✓] Navigator ready (Manual Mode)");
    
    Serial.println("\n========================================");
    Serial.println("    SYSTEM READY - Entering Main Loop");
    Serial.println("========================================");
    Serial.println("\nNEOPIXEL STATUS INDICATORS:");
    Serial.println("  [0] GPS:    RED=No Fix, GREEN=Fix");
    Serial.println("  [1] Mode:   BLUE=Manual, GREEN=Auto");
    Serial.println("  [2] Radio:  YELLOW=Connected, RED=Timeout");
    Serial.println("  [3] Rudder: CYAN=Magnet Detected");
    Serial.println("  [4] Sail:   MAGENTA=Magnet Detected");
    Serial.println("========================================\n");
    
    delay(1000);
}

void loop() {
    unsigned long currentMillis = millis();
    
    // ===== 1. SENSOR UPDATES (20 Hz) =====
    if (currentMillis - lastSensorUpdate >= SENSOR_INTERVAL) {
        lastSensorUpdate = currentMillis;
        sensors.update();
    }
    
    // ===== 2. CHECK FOR INCOMING COMMANDS =====
    if (radioConnected && comms.checkReceive()) {
        lastRadioRx = currentMillis;
        
        ControlPacket cmd = comms.getLastControl();
        
        // Validate packet (safety check)
        if (!IS_VALID_RUDDER(cmd.rudder) || !IS_VALID_SAIL(cmd.sail) || !IS_VALID_MODE(cmd.mode)) {
            Serial.println("WARNING: Invalid control packet received - ignoring");
        } else {
            // Apply mode change
            if (cmd.mode == 1) {
                // Autonomous mode
                navigator.setMode(MODE_AUTONOMOUS);
                Serial.println(">>> AUTONOMOUS MODE ACTIVATED");
            } else {
                // Manual mode - apply joystick commands directly
                navigator.setMode(MODE_MANUAL);
                actuators.setRudder(cmd.rudder);
                actuators.setSail(cmd.sail);
                
                Serial.print(">>> Manual: R=");
                Serial.print(cmd.rudder);
                Serial.print(" S=");
                Serial.println(cmd.sail);
            }
        }
        
        // Check for waypoint commands
        WaypointPacket wp = comms.getLastWaypoint();
        if (comms.hasNewWaypoint()) {
            Serial.print(">>> Waypoint received: ");
            Serial.print(wp.targetLat, 6);
            Serial.print(", ");
            Serial.println(wp.targetLon, 6);
            
            navigator.setTarget(wp.targetLat, wp.targetLon);
            comms.clearNewWaypointFlag();
        }
    }
    
    // ===== 3. NAVIGATION CALCULATIONS (10 Hz) =====
    if (currentMillis - lastNavUpdate >= NAV_INTERVAL) {
        lastNavUpdate = currentMillis;
        
        // Build current state
        NavState state;
        state.currentLat = sensors.getLatitude();
        state.currentLon = sensors.getLongitude();
        state.currentHeading = sensors.getHeading();
        state.windAngle = sensors.getWindAngle();
        
        // Run navigation
        navigator.update(state);
        
        // If autonomous, apply nav outputs
        if (navigator.getMode() == MODE_AUTONOMOUS) {
            int desiredRudder = navigator.getDesiredRudder();
            int desiredSail = navigator.getDesiredSail();
            
            actuators.setRudder(desiredRudder);
            actuators.setSail(desiredSail);
        }
    }
    
    // ===== 4. NEOPIXEL STATUS UPDATES (10 Hz) =====
    if (currentMillis - lastNeoPixelUpdate >= NEOPIXEL_INTERVAL) {
        lastNeoPixelUpdate = currentMillis;
        updateNeoPixels(currentMillis);
    }
    
    // ===== 5. SEND TELEMETRY (1 Hz) =====
    if (currentMillis - lastTelemetry >= TELEMETRY_INTERVAL) {
        lastTelemetry = currentMillis;
        
        // Build telemetry packet
        TelemetryPacket telem;
        telem.type = PKT_TELEMETRY;
        telem.gpsFixQuality = sensors.hasGPSFix() ? 1 : 0;
        telem.reserved[0] = 0;
        telem.reserved[1] = 0;
        telem.lat = sensors.getLatitude();
        telem.lon = sensors.getLongitude();
        telem.heading = sensors.getHeading();
        telem.windAngle = sensors.getWindAngle();
        
        // Send via radio if connected
        if (radioConnected) {
            comms.sendTelemetry(telem);
        }
        
        // Print to serial for debugging
        printTelemetry(telem);
    }
    
    // ===== 6. SEND STATUS (0.2 Hz = every 5 seconds) =====
    if (currentMillis - lastStatus >= STATUS_INTERVAL) {
        lastStatus = currentMillis;
        
        // Build comprehensive status packet
        StatusPacket status;
        status.type = PKT_STATUS;
        status.gpsFixQuality = sensors.hasGPSFix() ? 1 : 0;
        status.satCount = sensors.getSatelliteCount();
        status.currentMode = navigator.getMode();
        
        // Navigation
        status.lat = sensors.getLatitude();
        status.lon = sensors.getLongitude();
        status.heading = sensors.getHeading();
        status.windAngle = sensors.getWindAngle();
        
        // Actuator Feedback
        status.rudderAngle = sensors.getRudderAngle();
        status.sailAngle = sensors.getSailAngle();
        
        // Power System
        status.batteryServo = sensors.getBatteryServoVoltage();
        status.batteryLogic = sensors.getBatteryLogicVoltage();
        
        // Send via radio if connected
        if (radioConnected) {
            comms.sendStatus(status);
        }
        
        // Print to serial for debugging
        printStatus(status);
    }
}

// ===== NEOPIXEL STATUS UPDATE =====
void updateNeoPixels(unsigned long currentMillis) {
    // Pixel 0: GPS Status
    if (sensors.hasGPSFix()) {
        pixels.setPixelColor(0, COLOR_GREEN);
    } else {
        // Blink red if no fix
        if (currentMillis % 1000 < 500) {
            pixels.setPixelColor(0, COLOR_RED);
        } else {
            pixels.setPixelColor(0, COLOR_OFF);
        }
    }
    
    // Pixel 1: Navigation Mode
    if (navigator.getMode() == MODE_AUTONOMOUS) {
        pixels.setPixelColor(1, COLOR_GREEN);  // Autonomous
    } else {
        pixels.setPixelColor(1, COLOR_BLUE);   // Manual
    }
    
    // Pixel 2: Radio Status
    if (radioConnected) {
        if (currentMillis - lastRadioRx < RADIO_TIMEOUT) {
            pixels.setPixelColor(2, COLOR_YELLOW);  // Active connection
        } else {
            // Blink orange for timeout warning
            if (currentMillis % 1000 < 500) {
                pixels.setPixelColor(2, COLOR_ORANGE);
            } else {
                pixels.setPixelColor(2, COLOR_OFF);
            }
        }
    } else {
        pixels.setPixelColor(2, COLOR_RED);  // Radio failed
    }
    
    // Pixel 3: Rudder Angle Sensor
    float rudderAngle = sensors.getRudderAngle();
    if (rudderAngle > 0.5 && rudderAngle != -999) {
        pixels.setPixelColor(3, COLOR_CYAN);
    } else {
        pixels.setPixelColor(3, COLOR_OFF);
    }
    
    // Pixel 4: Sail Angle Sensor
    float sailAngle = sensors.getSailAngle();
    if (sailAngle > 0.5 && sailAngle != -999) {
        pixels.setPixelColor(4, COLOR_MAGENTA);
    } else {
        pixels.setPixelColor(4, COLOR_OFF);
    }
    
    pixels.show();
}

// ===== TELEMETRY DISPLAY (Lightweight) =====
void printTelemetry(const TelemetryPacket& telem) {
    Serial.println("======== TELEMETRY ========");
    
    // Mode
    Serial.print("Mode: ");
    Serial.println(navigator.getMode() == MODE_AUTONOMOUS ? "AUTONOMOUS" : "MANUAL");
    
    // GPS
    Serial.print("GPS: ");
    if (telem.gpsFixQuality > 0) {
        Serial.print(telem.lat, 6);
        Serial.print(", ");
        Serial.print(telem.lon, 6);
        Serial.println(" [FIX]");
    } else {
        Serial.println("No Fix");
    }
    
    // Heading & Wind
    Serial.print("Heading: ");
    Serial.print(telem.heading, 1);
    Serial.println("°");
    
    Serial.print("Wind: ");
    Serial.print(telem.windAngle, 1);
    Serial.println("°");
    
    // Radio Status
    if (radioConnected) {
        Serial.print("Radio: ");
        if (millis() - lastRadioRx < RADIO_TIMEOUT) {
            Serial.println("Connected");
        } else {
            Serial.println("Timeout (no rx)");
        }
    } else {
        Serial.println("Radio: FAILED");
    }
    
    Serial.println("===========================\n");
}

// ===== STATUS DISPLAY (Comprehensive) =====
void printStatus(const StatusPacket& status) {
    Serial.println("========================================");
    Serial.println("         COMPREHENSIVE STATUS");
    Serial.println("========================================");
    
    // Navigation
    Serial.println("NAVIGATION:");
    Serial.print("  Position: ");
    Serial.print(status.lat, 6);
    Serial.print(", ");
    Serial.println(status.lon, 6);
    Serial.print("  Heading:  ");
    Serial.print(status.heading, 1);
    Serial.println("°");
    Serial.print("  Wind:     ");
    Serial.print(status.windAngle, 1);
    Serial.println("°");
    
    // Actuators
    Serial.println("\nACTUATORS:");
    Serial.print("  Rudder:   ");
    Serial.print(status.rudderAngle, 1);
    Serial.println("°");
    Serial.print("  Sail:     ");
    Serial.print(status.sailAngle, 1);
    Serial.println("°");
    
    // Power
    Serial.println("\nPOWER:");
    Serial.print("  Servo:    ");
    Serial.print(status.batteryServo, 2);
    Serial.println(" V");
    Serial.print("  Logic:    ");
    Serial.print(status.batteryLogic, 2);
    Serial.println(" V");
    
    // GPS
    Serial.println("\nGPS:");
    Serial.print("  Fix:      ");
    Serial.println(status.gpsFixQuality > 0 ? "YES" : "NO");
    Serial.print("  Sats:     ");
    Serial.println(status.satCount);
    
    // System
    Serial.println("\nSYSTEM:");
    Serial.print("  Mode:     ");
    Serial.println(status.currentMode == MODE_AUTONOMOUS ? "AUTONOMOUS" : "MANUAL");
    
    Serial.println("========================================\n");
}
