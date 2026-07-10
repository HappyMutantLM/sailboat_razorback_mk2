#include "Comms.h"
#include <SPI.h>

CommsManager::CommsManager() {
    _radioModule = new Module(LORA_CS, LORA_DIO0, LORA_RST, LORA_DIO1, SPI);
    _radio = new SX1276(_radioModule);

    // Initialize with safe defaults
    _lastControl.type = PKT_CONTROL;
    _lastControl.rudder = 0;
    _lastControl.sail = 50;
    _lastControl.mode = 0;  // Manual
    _newCommandFlag = false;

    _lastWaypoint.type = PKT_WAYPOINT;
    _lastWaypoint.targetLat = 0.0;
    _lastWaypoint.targetLon = 0.0;
    _lastWaypoint.waypointID = 0;
    _newWaypointFlag = false;
}

bool CommsManager::begin() {
    // === STEP 1: Explicitly configure CS and RST pins ===
    Serial.println("  Configuring LoRa pins...");
    pinMode(LORA_CS, OUTPUT);
    digitalWrite(LORA_CS, HIGH);   // Deselect chip
    pinMode(LORA_RST, OUTPUT);
    digitalWrite(LORA_RST, HIGH);  // Not in reset
    delay(10);

    // === STEP 2: Hard reset the RFM95 ===
    Serial.println("  Resetting RFM95...");
    digitalWrite(LORA_RST, LOW);
    delay(100);                    // SX1276 datasheet: 100us minimum, 100ms to be safe
    digitalWrite(LORA_RST, HIGH);
    delay(100);                    // Allow chip to boot after reset
    Serial.println("  Reset complete");

    // === STEP 3: Verify pin states ===
    Serial.print("  CS  pin state: "); Serial.println(digitalRead(LORA_CS)  ? "HIGH (ok)" : "LOW (problem!)");
    Serial.print("  RST pin state: "); Serial.println(digitalRead(LORA_RST) ? "HIGH (ok)" : "LOW (problem!)");
    Serial.print("  G0  pin state: "); Serial.println(digitalRead(LORA_DIO0));

    // === STEP 4: Raw SPI diagnostic ===
    Serial.println("  Raw SPI register read test...");
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(LORA_CS, LOW);
    delayMicroseconds(100);
    byte reg = SPI.transfer(0x42);  // Read version register address
    byte val = SPI.transfer(0x00);  // Clock out the value
    digitalWrite(LORA_CS, HIGH);
    SPI.endTransaction();

    Serial.print("  Version register (should be 0x12): 0x");
    Serial.println(val, HEX);

    if (val == 0x12) {
        Serial.println("  -> SPI OK, chip found.");
    } else if (val == 0x00) {
        Serial.println("  -> Got 0x00: MISO stuck low or chip not responding.");
    } else if (val == 0xFF) {
        Serial.println("  -> Got 0xFF: MISO floating, CS not reaching chip.");
    } else {
        Serial.println("  -> Unexpected value: possible bus contention.");
    }

    // === STEP 5: Initialize LoRa ===
    Serial.print("  Initializing SX1276 @ 915.0 MHz... ");
    int state = _radio->begin(915.0);

    if (state != RADIOLIB_ERR_NONE) {
        Serial.print("FAILED, error code: ");
        Serial.println(state);
        switch(state) {
            case -2: Serial.println("  -> RADIOLIB_ERR_CHIP_NOT_FOUND: SPI not reaching chip"); break;
            case -3: Serial.println("  -> RADIOLIB_ERR_MEMORY_ALLOCATION_FAILED"); break;
            case -6: Serial.println("  -> RADIOLIB_ERR_INVALID_FREQUENCY"); break;
            default: Serial.println("  -> Unknown error"); break;
        }
        return false;
    }

    Serial.println("OK");
    _radio->setOutputPower(20);

    // Start in receive mode — stays here until we explicitly transmit
    _radio->startReceive();

    return true;
}

void CommsManager::sendTelemetry(const TelemetryPacket& packet) {
    _radio->startTransmit((uint8_t*)&packet, sizeof(TelemetryPacket));
    delay(100);             // Allow transmission to complete
    _radio->startReceive(); // Return to RX mode
}

void CommsManager::sendStatus(const StatusPacket& packet) {
    _radio->startTransmit((uint8_t*)&packet, sizeof(StatusPacket));
    delay(100);             // Allow transmission to complete
    _radio->startReceive(); // Return to RX mode
}

bool CommsManager::checkReceive() {
    int len = _radio->getPacketLength();

    if (len <= 0) return false;

    uint8_t buffer[256];
    int state = _radio->receive(buffer, len);

    if (state != RADIOLIB_ERR_NONE) {
        _radio->startReceive(); // Re-arm even on error
        return false;
    }

    uint8_t pktType = buffer[0];

    // --- Control Packet ---
    if (pktType == PKT_CONTROL && len == sizeof(ControlPacket)) {
        memcpy(&_lastControl, buffer, sizeof(ControlPacket));
        _newCommandFlag = true;

        Serial.print("RX Control: R=");
        Serial.print(_lastControl.rudder);
        Serial.print(" S=");
        Serial.print(_lastControl.sail);
        Serial.print(" M=");
        Serial.println(_lastControl.mode);

        _radio->startReceive();
        return true;
    }

    // --- Waypoint Packet ---
    else if (pktType == PKT_WAYPOINT && len == sizeof(WaypointPacket)) {
        memcpy(&_lastWaypoint, buffer, sizeof(WaypointPacket));
        _newWaypointFlag = true;

        Serial.print("RX Waypoint: ");
        Serial.print(_lastWaypoint.targetLat, 6);
        Serial.print(", ");
        Serial.println(_lastWaypoint.targetLon, 6);

        _radio->startReceive();
        return true;
    }

    // --- Mode Change Packet ---
    else if (pktType == PKT_MODE_CHANGE && len == sizeof(ModeChangePacket)) {
        ModeChangePacket mc;
        memcpy(&mc, buffer, sizeof(ModeChangePacket));
        _lastControl.mode = mc.mode;
        _newCommandFlag = true;

        Serial.print("RX Mode Change: ");
        Serial.println(mc.mode ? "AUTO" : "MANUAL");

        _radio->startReceive();
        return true;
    }

    // --- Reset Packet ---
    else if (pktType == PKT_RESET && len == sizeof(ResetPacket)) {
        ResetPacket rp;
        memcpy(&rp, buffer, sizeof(ResetPacket));

        if (rp.magic == RESET_MAGIC) {
            Serial.println(">>> REMOTE RESET COMMANDED — rebooting...");
            Serial.flush();
            delay(100);
            NVIC_SystemReset();  // SAMD51 software reset — does not return
        } else {
            Serial.println("RX Reset: IGNORED (bad magic byte)");
        }

        _radio->startReceive();
        return true;
    }

    // --- Unknown packet type — re-arm and ignore ---
    _radio->startReceive();
    return false;
}
