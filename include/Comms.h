#ifndef COMMS_H
#define COMMS_H

#include <Arduino.h>
#include <RadioLib.h>
#include "Protocol.h"

// Define pins for Feather M4 Express + RFM95 Breakout
// VERIFIED WIRING:
// SPI: MOSI=MO, MISO=MI, SCK=SCK (hardware SPI)
#define LORA_CS   10  // Chip Select
#define LORA_DIO0 6   // Interrupt (G0)
#define LORA_RST  11  // Reset
#define LORA_DIO1 -1  // Not used (set to -1)

class CommsManager {
public:
    CommsManager();
    bool begin();
    
    // Send telemetry (1 Hz)
    void sendTelemetry(const TelemetryPacket& packet);
    
    // Send status (0.2 Hz or on-demand)
    void sendStatus(const StatusPacket& packet);
    
    // Check for incoming commands
    bool checkReceive();
    
    // Getters for latest received command
    ControlPacket getLastControl() { return _lastControl; }
    bool hasNewCommand() { return _newCommandFlag; }
    void clearNewCommandFlag() { _newCommandFlag = false; }
    
    // Getters for latest received waypoint
    WaypointPacket getLastWaypoint() { return _lastWaypoint; }
    bool hasNewWaypoint() { return _newWaypointFlag; }
    void clearNewWaypointFlag() { _newWaypointFlag = false; }

private:
    Module* _radioModule;
    SX1276* _radio;
    
    ControlPacket _lastControl;
    bool _newCommandFlag;
    
    WaypointPacket _lastWaypoint;
    bool _newWaypointFlag;
};

#endif
