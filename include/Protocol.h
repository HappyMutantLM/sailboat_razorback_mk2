// ============================================================================
// RAZORBACK MK.2 - UNIFIED COMMUNICATION PROTOCOL
// ============================================================================
// This file is SHARED between:
//   - Boat (Feather M4 Express)
//   - Controller (Feather M0 RFM95)
//   - Base Station Dongle (Feather M0 LoRa)
//   - Base Station Python (uses struct definitions for unpacking)
//
// CRITICAL: All structs use __attribute__((packed)) to prevent padding
// CRITICAL: All multi-byte values use little-endian (x86/ARM default)
// ============================================================================

#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

// ============================================================================
// PACKET TYPE IDENTIFIERS
// ============================================================================
#define PKT_CONTROL      0x01  // Controller/Base → Boat (manual control)
#define PKT_TELEMETRY    0x02  // Boat → Base/Controller (lightweight, high-rate)
#define PKT_WAYPOINT     0x03  // Base → Boat (set navigation target)
#define PKT_MODE_CHANGE  0x04  // Base/Controller → Boat (autonomous/manual switch)
#define PKT_STATUS       0x05  // Boat → Base (comprehensive telemetry, low-rate)
#define PKT_RESET        0x06  // Controller/Base → Boat (software reset)

// ============================================================================
// CONTROL PACKET (Controller/Base → Boat)
// ============================================================================
// Sent by: Controller (joystick), Base Station (override)
// Rate: 10 Hz (controller), as-needed (base)
// Size: 6 bytes
// ============================================================================
struct ControlPacket {
    uint8_t type;        // Always 0x01
    int8_t  rudder;      // -100 to +100 (LEFT to RIGHT)
    uint8_t sail;        // 0 to 100 (TIGHT to LOOSE)
    uint8_t mode;        // 0 = Manual, 1 = Autonomous
    uint8_t reserved[2]; // Future use (checksum, sequence number, etc.)
} __attribute__((packed));

// ============================================================================
// TELEMETRY PACKET (Boat → Base/Controller)
// ============================================================================
// Sent by: Boat
// Rate: 1 Hz (or as configured)
// Size: 20 bytes (ARM compiler packs efficiently: 1+1+2 padding + 4*4 floats = 20)
// Purpose: High-rate position/heading data for map display
// ============================================================================
struct TelemetryPacket {
    uint8_t type;           // Always 0x02
    uint8_t gpsFixQuality;  // 0=No fix, 1=GPS fix, 2=DGPS
    uint8_t reserved[2];    // Padding to align floats on 4-byte boundary
    float   lat;            // Latitude (decimal degrees)
    float   lon;            // Longitude (decimal degrees)
    float   heading;        // Compass heading (0-360°, True North if GPS fix)
    float   windAngle;      // Apparent wind angle (0-360°, 0=bow, 180=stern)
} __attribute__((packed));

// ============================================================================
// WAYPOINT PACKET (Base → Boat)
// ============================================================================
// Sent by: Base Station
// Rate: On-demand (user clicks map or enters coordinates)
// Size: 12 bytes
// Purpose: Set autonomous navigation target
// ============================================================================
struct WaypointPacket {
    uint8_t type;           // Always 0x03
    float   targetLat;      // Target latitude (decimal degrees)
    float   targetLon;      // Target longitude (decimal degrees)
    uint8_t waypointID;     // Sequence number (for multi-waypoint routes)
    uint8_t reserved[2];    // Future use
} __attribute__((packed));

// ============================================================================
// MODE CHANGE PACKET (Base/Controller → Boat)
// ============================================================================
// Sent by: Controller (button press), Base Station (GUI button)
// Rate: On-demand (state change only)
// Size: 4 bytes
// Purpose: Switch between manual RC and autonomous modes
// ============================================================================
struct ModeChangePacket {
    uint8_t type;           // Always 0x04
    uint8_t mode;           // 0 = Manual, 1 = Autonomous
    uint8_t reserved[2];    // Future use
} __attribute__((packed));

// ============================================================================
// STATUS PACKET (Boat → Base)
// ============================================================================
// Sent by: Boat
// Rate: 0.2 Hz (every 5 seconds) or on-demand
// Size: 36 bytes
// Purpose: Comprehensive system health and sensor data
// ============================================================================
struct StatusPacket {
    uint8_t type;           // Always 0x05
    uint8_t gpsFixQuality;  // 0=No fix, 1=GPS, 2=DGPS
    uint8_t satCount;       // Number of satellites in view
    uint8_t currentMode;    // 0=Manual, 1=Autonomous

    // Navigation (all floats grouped together for alignment)
    float   lat;            // Latitude (decimal degrees)
    float   lon;            // Longitude (decimal degrees)
    float   heading;        // Compass heading (0-360°)
    float   windAngle;      // Apparent wind angle (0-360°)

    // Actuator Feedback (from AS5600 sensors)
    float   rudderAngle;    // Actual rudder position (degrees, -45 to +45)
    float   sailAngle;      // Actual sail position (degrees, 0 to 90)

    // Power System
    float   batteryServo;   // Servo battery voltage (6.6V LiFe nominal)
    float   batteryLogic;   // Logic battery voltage (3.7V LiPo nominal)
} __attribute__((packed));

// ============================================================================
// RESET PACKET (Controller/Base → Boat)
// ============================================================================
// Sent by: Controller (button combo), Base Station (GUI button)
// Rate: On-demand only
// Size: 4 bytes
// Purpose: Trigger a remote software reset of the boat MCU.
// SAFETY: magic byte must equal RESET_MAGIC (0x52) or reset will be ignored.
// This prevents accidental resets from corrupt or replayed packets.
// ============================================================================
#define RESET_MAGIC 0x52  // 'R' for RAZORBACK

struct ResetPacket {
    uint8_t type;           // Always 0x06
    uint8_t magic;          // Must equal RESET_MAGIC (0x52) to execute
    uint8_t reserved[2];    // Future use
} __attribute__((packed));

// ============================================================================
// PYTHON STRUCT FORMAT STRINGS (for base_station.py)
// ============================================================================
// Use with struct.unpack() in Python
//
// ControlPacket:     '<BbBB2x'    (6 bytes: type, rudder, sail, mode, 2x reserved)
// TelemetryPacket:   '<BB2xffff'  (20 bytes: type, gps, 2x reserved, 4 floats)
// WaypointPacket:    '<BfffB2x'   (12 bytes: type, lat, lon, id, 2x reserved)
// ModeChangePacket:  '<BB2x'      (4 bytes: type, mode, 2x reserved)
// StatusPacket:      '<4Bffffffff' (36 bytes: type, gps, sat, mode, 8 floats)
// ResetPacket:       '<BB2x'      (4 bytes: type, magic, 2x reserved)
//
// Legend:
//   B = uint8_t (unsigned char)
//   b = int8_t (signed char)
//   f = float (4 bytes, IEEE 754)
//   x = padding byte (skip)
//   < = little-endian

// ============================================================================
// VALIDATION MACROS
// ============================================================================
#define IS_VALID_PACKET_TYPE(t) ((t) >= PKT_CONTROL && (t) <= PKT_RESET)

#define IS_VALID_RUDDER(r)  ((r) >= -100 && (r) <= 100)
#define IS_VALID_SAIL(s)    ((s) >= 0 && (s) <= 100)
#define IS_VALID_MODE(m)    ((m) == 0 || (m) == 1)

#define IS_VALID_LAT(lat)   ((lat) >= -90.0 && (lat) <= 90.0)
#define IS_VALID_LON(lon)   ((lon) >= -180.0 && (lon) <= 180.0)

// ============================================================================
// SIZE ASSERTIONS (compile-time validation)
// ============================================================================
// These will cause compilation errors if struct sizes are wrong
// Sizes verified on SAMD51 (Feather M4) with ARM GCC compiler

static_assert(sizeof(ControlPacket) == 6,    "ControlPacket size mismatch!");
static_assert(sizeof(TelemetryPacket) == 20, "TelemetryPacket size mismatch!");
static_assert(sizeof(WaypointPacket) == 12,  "WaypointPacket size mismatch!");
static_assert(sizeof(ModeChangePacket) == 4, "ModeChangePacket size mismatch!");
static_assert(sizeof(StatusPacket) == 36,    "StatusPacket size mismatch!");
static_assert(sizeof(ResetPacket) == 4,      "ResetPacket size mismatch!");

#endif // PROTOCOL_H
