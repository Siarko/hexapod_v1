#ifndef BLACKBOX_RECORD_H2S_H
#define BLACKBOX_RECORD_H2S_H

#include <stdint.h>
#include <string.h>
#include <math.h>
#include "../control/wireUnits.h"

/*
 * Black box file format (docs/firmware.md "Black box"; decoders: tools/blackbox.py, the simulator's BlackboxFile).
 * One file per walk / manual session, /blackbox/NNNNN.hbb: a 512 B header, then fixed size records (Header.recordSize), little
 * endian, packed. Version 4 (2026-10-24: 96 B records - the tick got a second flags byte (stick mode TILT), the
 * planner's commanded velocity and the crawl's next leg; the 1 Hz SYSTEM record). Versions 1-3: 80 B records (v2
 * added the speed governor and made dropped 1 byte, v3 the body tilt instead of the battery minimum) - the decoders
 * read 1-4.
 * No Arduino dependencies, unit tested on the host.
 */
namespace Blackbox {

    const uint16_t FORMAT_VERSION = 4;
    const int HEADER_SIZE = 512;
    const int RECORD_SIZE = 96;
    /** Versions 1-3 (older recordings on the card - the listing reads them too) */
    const int RECORD_SIZE_V3 = 80;
    const int LEGS = 6;
    static const char MAGIC[8] = {'H', 'E', 'X', 'B', 'B', 0, 0, 0};

    enum RecordType : uint8_t { TICK = 1, EVENT = 2, SYSTEM = 3 };

    /** TICK flags */
    enum TickFlag : uint8_t {
        FLAG_COMMAND_FRESH = 1,     // a remote's command (walk) / pose (manual) arrived within its timeout
        FLAG_ACTIVE = 2,            // the remote's STAND UP / LIE DOWN: up
        FLAG_MANUAL_DRIVER = 4,     // the manual driver moves the legs (manual mode, or stepping back to walk)
        FLAG_BATTERY_VALID = 8,
        FLAG_BATTERY_LOW = 16,
        FLAG_GAIT_STARTED = 32,
        FLAG_QUADRUPED = 64,        // the remote's 4 LEGS: on
        FLAG_DANCE = 128,           // dancing (four legs, the remote's DANCE)
    };

    /** TICK flags2 (version 4) */
    enum TickFlag2 : uint8_t {
        FLAG2_TILT = 1,             // the remote's stick mode TILT: the right stick tilts the body (no crab, no height)
        FLAG2_IMU = 2,              // (2026-10-25 only, firmware 1c0b070 and older) imuUpX / imuUpY held roll / pitch, 0.0001 rad
        FLAG2_IMU_UP = 4,           // imuUpX / imuUpY / imuYawRate hold a reading: the up vector (see Tick)
        FLAG2_IMU_DOWN = 8,         // with FLAG2_IMU_UP: the up vector's z is negative (upside down)
        FLAG2_LEVEL = 16,           // the remote's LEVEL: the IMU levels the body (the planner's tilt = its command)
    };

    /** EVENT codes - a and b depend on the code */
    enum EventCode : uint8_t {
        EV_SESSION = 1,         // a = esp_reset_reason() of this boot, b = millis() at the start; text = build time
        EV_MODE_REQUEST = 2,    // a = requested BoardMode, b = 1 accepted / 0 refused
        EV_GAIT_START = 3,      // a = 1 started / 0 no start pose
        EV_MANUAL_RETURN = 4,   // the legs step back from manual to the gait
        EV_CLOCK = 5,           // the remote's clock: a = high, b = low 32 bits of its Unix time in ms, at record ms
        EV_MARK = 6,            // "Mark in log" on a remote; text = what it sent
        EV_INVALID_LEGS = 7,    // a = bit mask of planner legs not driven (servo travel)
        EV_TEXT = 8,            // anything else; text
        EV_RESET = 9,           // the robot reset here: a = esp_reset_reason() of the next boot, b = tail records
                                // appended after the next boot (the last ~1.3 s, from RTC memory - tail.h)
        EV_CONTROLLER_LOST = 10,// the controller lost (Control::ControllerWatchdog): a = 1 lost, lying down; 2 lying,
                                // the menu; 3 lying down timed out (or no gait), the menu
        EV_IMU_STATE = 11,      // the IMU's state changed: a = ImuFrame::State (0 upright, 1 tipped, 2 upside down),
                                // b = the tilt, 0.1 deg
        EV_IMU_LEVEL = 12,      // the level calibration ended: a = 1 done / 0 failed, b = ImuLevel::Reason; text = the
                                // measured up vector
        EV_SERVOS_OFF = 13,     // the servos cut (Control::TipGuard): a = its Reason (1 tipped, 2 tilt not held),
                                // b = the tilt / deviation, 0.1 deg
        EV_HEALTH = 15,         // a problem (diagnostics/health.h, 2026-10-26): a = Health::Problem, b = 1 appeared /
                                // 0 cleared; text = the OLED's line
        EV_LINK = 14,           // a remote's link (2026-10-25, the dropped links): a = LinkEvent, b = the free heap
                                // then (bytes); text = the WebSocket client "#id ip" / the station's MAC
    };

    /** EV_LINK's a */
    enum LinkEvent : uint8_t { LINK_WS_CONNECTED = 1, LINK_WS_DISCONNECTED = 2, LINK_WS_ERROR = 3, LINK_STATION_JOINED = 4,
                               LINK_STATION_LEFT = 5, LINK_WS_CLOSED_OVER_LIMIT = 6 };

    /** Every control tick in walk / manual (1 Hz in the other modes) */
    struct __attribute__((packed)) Tick{
        uint8_t type = TICK;
        uint8_t mode = 0;           // BoardMode::Mode
        uint8_t posture = 0;        // Gait::GaitPlanner::Posture
        uint8_t swinging = 0;       // bit i = planner leg i in the air
        uint32_t ms = 0;            // millis()
        uint8_t driven = 0;         // bit i = planner leg i commanded this tick
        uint8_t flags = 0;          // TickFlag
        int8_t sticks[4] = {};      // the remote's leftX, leftY, rightX, rightY, -100..100
        uint8_t maxSpeed = 0;       // mm/s, 0 = not given
        uint8_t stepHeight = 0;     // mm, 0 = not given
        uint16_t speedScale = 0;    // x 1000
        int16_t stabilityMargin = 0;// 0.1 mm
        float pose[4] = {};         // body x, y, z mm, yaw rad (world)
        int16_t joints[LEGS * 3] = {}; // geometric joint angles, planner legs (LF..RF), coxa / femur / tibia, 0.1 deg
        uint16_t batteryMv = 0;
        int8_t roll = 0;            // body tilt, 0.5 deg (v2: uint16 batteryMinMv - follows from batteryMv)
        int8_t pitch = 0;
        uint16_t workUs = 0;        // this tick's work so far (before the display), us, at most 65535
        uint8_t dropped = 0;        // records lost since boot (the buffer was full), at most 255
        uint8_t governor = 0;       // the speed governor's share of the command x 200 (200 = not limited)
        // version 4
        uint8_t flags2 = 0;         // TickFlag2
        int8_t crawlNext = -1;      // on four legs: the planner leg the crawl lifts next (-1 = none)
        int16_t velocity[3] = {};   // the planner's commanded body velocity (sticks, governor, acceleration):
                                    // x, y 0.1 mm/s (body frame), yaw mrad/s
        int16_t heightSpeed = 0;    // the body's height rate, 0.1 mm/s
        // 2026-10-25, in the former 6 reserved bytes (FLAG2_IMU_UP): the IMU's up vector in the body frame, x and y
        // x 30000 (z = +-sqrt(1 - x^2 - y^2), FLAG2_IMU_DOWN = negative - every orientation, no Euler angles); its yaw
        // rate, 0.001 rad/s (> 0 = to the left). FLAG2_IMU (firmware 1c0b070 and older): roll / pitch, 0.0001 rad
        int16_t imuUpX = 0;
        int16_t imuUpY = 0;
        int16_t imuYawRate = 0;
    };

    /** Once a second while recording: how the board is doing (diagnostics/systemStats.h) */
    struct __attribute__((packed)) System{
        uint8_t type = SYSTEM;
        uint8_t controller = 0;     // who holds the control token: 0 none, 1 serial, 2 simulator, 3 app, 4 gamepad
        uint8_t wifiClients = 0;    // stations on the hotspot
        uint8_t reserved0 = 0;
        uint32_t ms = 0;
        uint32_t heapFree = 0;      // bytes, now
        uint32_t heapMin = 0;       // the least since boot
        uint32_t heapLargest = 0;   // the largest free block
        uint16_t idle[2] = {};      // the share of the last second each core was idle, 1/1000
        uint16_t stackFree[4] = {}; // the least free stack since boot, bytes: control loop, web task, black box
                                    // writer, AsyncTCP (0xFFFF = task not found)
        uint16_t loopMaxUs = 0;     // the slowest control tick's work in the last second, us
        uint16_t sdWriteMaxMs = 0;  // the black box's slowest block write / flush of this file, ms
        uint16_t sdFlushMaxMs = 0;
        uint16_t queueMax = 0;      // the most records waiting in the black box queue, since boot
        uint32_t overruns = 0;      // control ticks over their period, since boot
        uint32_t dropped = 0;       // records lost, since boot
        uint16_t stackFreeImu = 0;  // as stackFree, the IMU's read task (since 2026-10-25; 0 before = not recorded)
        uint8_t reserved[46] = {};
    };

    struct __attribute__((packed)) Event{
        uint8_t type = EVENT;
        uint8_t code = 0;           // EventCode
        uint16_t reserved = 0;
        uint32_t ms = 0;
        int32_t a = 0;
        int32_t b = 0;
        char text[RECORD_SIZE - 16] = {};   // zero terminated (version 1-3: 64 B)
    };

    struct __attribute__((packed)) Header{
        char magic[8];
        uint16_t version = FORMAT_VERSION;
        uint16_t headerSize = HEADER_SIZE;
        uint16_t recordSize = RECORD_SIZE;
        uint16_t legs = LEGS;
        uint32_t session = 0;       // the file number
        uint32_t startMs = 0;       // millis() when the file was created
        char build[32] = {};        // firmware build time
        // calibration per planner leg (LF..RF): servo command at geometric angle 0, deg, and inversion
        float offsetDeg[LEGS * 3] = {};
        uint8_t inverted[LEGS * 3] = {};
        uint8_t firmwareLeg[LEGS] = {}; // firmware leg index (0 = leg 1) of each planner leg
        // Unix time (ms) of startMs from a remote's clock (the robot has none); 0 = unknown. Filled in later
        // if the clock arrives after the file was created. Added 2026-10-19 in the padding (older: 0)
        int64_t startUnixMs = 0;
        // random, tells recordings with the same file number apart (a new card starts at 00001 again; tools/
        // blackbox.py pull). Added 2026-10-20 in the padding (older: 0)
        uint32_t recordingId = 0;
        uint8_t padding[HEADER_SIZE - 8 - 8 - 8 - 32 - LEGS * 3 * 4 - LEGS * 3 - LEGS - 8 - 4] = {};

        Header(){ memcpy(magic, MAGIC, sizeof(magic)); }
    };

    static_assert(sizeof(Tick) == RECORD_SIZE, "a tick record is 96 bytes");
    static_assert(sizeof(Event) == RECORD_SIZE, "an event record is 96 bytes");
    static_assert(sizeof(System) == RECORD_SIZE, "a system record is 96 bytes");
    static_assert(sizeof(Header) == HEADER_SIZE, "the header is 512 bytes");

    inline int16_t tenthsOfDegree(float radians){
        float t = radians * WireFormat::TENTHS_PER_RADIAN;
        return (int16_t)(t > 32767 ? 32767 : t < -32767 ? -32767 : lroundf(t));
    }

    inline int8_t stick(int value){
        return (int8_t)(value > 127 ? 127 : value < -127 ? -127 : value);
    }

    inline uint16_t saturate16(uint32_t value){
        return (uint16_t)(value > 65535 ? 65535 : value);
    }

    /** rad -> 0.5 deg in an int8 (+-63.5 deg) */
    inline int8_t halfDegrees(float radians){
        float h = radians * (float)(360 / M_PI);
        return (int8_t)(h > 127 ? 127 : h < -127 ? -127 : lroundf(h));
    }

    inline uint8_t saturate8(uint32_t value){
        return (uint8_t)(value > 255 ? 255 : value);
    }

    inline Event event(EventCode code, uint32_t ms, int32_t a = 0, int32_t b = 0, const char* text = nullptr){
        Event e;
        e.code = code;
        e.ms = ms;
        e.a = a;
        e.b = b;
        if(text != nullptr){
            strncpy(e.text, text, sizeof(e.text) - 1);
        }
        return e;
    }
}

#endif
