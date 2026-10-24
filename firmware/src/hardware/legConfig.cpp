#include "legConfig.h"
#include <Arduino.h>
#include <Preferences.h>
#include "boardConfig.h"
#include "../gait/robotGeometry.h"
#include "../control/telemetry.h"
#include "../blackbox/record.h"
#include "../diagnostics/calibrationLogic.h"
#include "../diagnostics/servoTestLogic.h"

// every leg count in the firmware agrees (cleanup X-CONST): the board, the gait, the formats (telemetry, black box -
// fixed by their layouts), the board UI's modes
static_assert(LegConfig::LEG_COUNT == Gait::RobotGeometry::LEG_COUNT, "Board::LEGS vs the gait's geometry");
static_assert(Control::TELEMETRY_LEGS == Gait::RobotGeometry::LEG_COUNT, "telemetry samples");
static_assert(Blackbox::LEGS == Gait::RobotGeometry::LEG_COUNT, "black box records");
static_assert(sizeof(Board::LEG_AT) / sizeof(Board::LEG_AT[0]) == LegConfig::LEG_COUNT, "Board::LEG_AT");
static_assert(ServoCal::LEG_COUNT == LegConfig::LEG_COUNT && ServoTest::LEG_COUNT == LegConfig::LEG_COUNT, "the board UI's modes");

namespace LegConfig {

    // a leg's three channels (Board::LEGS) - one row of SERVO_IDS
#define BOARD_SERVOS(i) {Board::LEGS[i].servo[0], Board::LEGS[i].servo[1], Board::LEGS[i].servo[2]}
    const int SERVO_IDS[LEG_COUNT][3] = {
        BOARD_SERVOS(0), BOARD_SERVOS(1), BOARD_SERVOS(2), BOARD_SERVOS(3), BOARD_SERVOS(4), BOARD_SERVOS(5),
    };
#undef BOARD_SERVOS

    const int PLANNER_TO_FIRMWARE_LEG[LEG_COUNT] = {
        Board::LEG_AT[0] - 1, Board::LEG_AT[1] - 1, Board::LEG_AT[2] - 1,
        Board::LEG_AT[3] - 1, Board::LEG_AT[4] - 1, Board::LEG_AT[5] - 1,
    };

    bool isLegMapValid(){
        int seen = 0;
        for(int i = 0; i < LEG_COUNT; i++){
            int leg = PLANNER_TO_FIRMWARE_LEG[i];
            if(leg < 0 || leg >= LEG_COUNT || (seen & (1 << leg))){
                return false;
            }
            seen |= 1 << leg;
        }
        return true;
    }

    /** Board::LEGS[l]'s default calibration (offsets in degrees as double times DEG_TO_RAD_F - as the old hardware.h #defines did) */
    static LegMath::Calibration defaults(int l){
        const Board::LegHardware& h = Board::LEGS[l];
        return {(float)(h.offsetDeg[0] * LegMath::DEG_TO_RAD_F), (float)(h.offsetDeg[1] * LegMath::DEG_TO_RAD_F),
                (float)(h.offsetDeg[2] * LegMath::DEG_TO_RAD_F), h.inverted[0], h.inverted[1], h.inverted[2]};
    }

    static const LegMath::Calibration DEFAULTS[LEG_COUNT] = {
        defaults(0), defaults(1), defaults(2), defaults(3), defaults(4), defaults(5),
    };

    LegMath::Calibration calibration[LEG_COUNT] = {
        defaults(0), defaults(1), defaults(2), defaults(3), defaults(4), defaults(5),
    };

    // NVS: offsets in degrees, [leg][coxa, femur, tibia]
    static const char* NVS_NAMESPACE = "hexcal";
    static const char* NVS_OFFSETS = "offsets";
    static const int VALUE_COUNT = LEG_COUNT * 3;
    /** Anything beyond this is not a servo offset - corrupt data */
    static const float MAX_OFFSET_DEG = 360.0f;

    bool loadCalibration(){
        for(int l = 0; l < LEG_COUNT; l++){
            calibration[l] = DEFAULTS[l];
        }
        Preferences prefs;
        if(!prefs.begin(NVS_NAMESPACE, true)){
            return false;   // nothing saved yet
        }
        float degrees[VALUE_COUNT];
        bool read = prefs.getBytesLength(NVS_OFFSETS) == sizeof(degrees)
            && prefs.getBytes(NVS_OFFSETS, degrees, sizeof(degrees)) == sizeof(degrees);
        prefs.end();
        if(!read){
            return false;
        }
        for(int i = 0; i < VALUE_COUNT; i++){
            if(!isfinite(degrees[i]) || fabsf(degrees[i]) > MAX_OFFSET_DEG){
                Serial.print("Calibration: saved offsets are corrupt, using boardConfig.h\n");
                return false;
            }
        }
        for(int l = 0; l < LEG_COUNT; l++){
            for(int j = 0; j < 3; j++){
                LegMath::offset(calibration[l], j) = degrees[l * 3 + j] * LegMath::DEG_TO_RAD_F;
            }
        }
        return true;
    }

    bool saveCalibration(){
        float degrees[VALUE_COUNT];
        for(int l = 0; l < LEG_COUNT; l++){
            for(int j = 0; j < 3; j++){
                degrees[l * 3 + j] = LegMath::offset(calibration[l], j) * LegMath::RAD_TO_DEG_F;
            }
        }
        Preferences prefs;
        if(!prefs.begin(NVS_NAMESPACE, false)){
            return false;
        }
        bool written = prefs.putBytes(NVS_OFFSETS, degrees, sizeof(degrees)) == sizeof(degrees);
        // read it back: a write that "succeeded" once came back NOT_FOUND after a reboot
        float check[VALUE_COUNT];
        bool verified = written && prefs.getBytes(NVS_OFFSETS, check, sizeof(check)) == sizeof(check)
            && memcmp(check, degrees, sizeof(degrees)) == 0;
        prefs.end();
        return verified;
    }

    void printCalibration(Print& out){
        out.println("//Board::LEGS - paste into hardware/boardConfig.h to make these the defaults");
        for(int l = 0; l < LEG_COUNT; l++){
            const Board::LegHardware& h = Board::LEGS[l];
            out.printf("        {{%d, %d, %d}, {%.1f, %.1f, %.1f}, {%s, %s, %s}},   // %d\n", h.servo[0], h.servo[1], h.servo[2],
                       LegMath::offset(calibration[l], 0) * LegMath::RAD_TO_DEG_F, LegMath::offset(calibration[l], 1) * LegMath::RAD_TO_DEG_F,
                       LegMath::offset(calibration[l], 2) * LegMath::RAD_TO_DEG_F, h.inverted[0] ? "true" : "false",
                       h.inverted[1] ? "true" : "false", h.inverted[2] ? "true" : "false", l + 1);
        }
    }
}
