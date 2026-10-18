#include "legConfig.h"
#include <Arduino.h>
#include <Preferences.h>
#include "hardware.h"

namespace LegConfig {

    const int SERVO_IDS[LEG_COUNT][3] = {
        {COXA_1, FEMUR_1, TIBIA_1},
        {COXA_2, FEMUR_2, TIBIA_2},
        {COXA_3, FEMUR_3, TIBIA_3},
        {COXA_4, FEMUR_4, TIBIA_4},
        {COXA_5, FEMUR_5, TIBIA_5},
        {COXA_6, FEMUR_6, TIBIA_6},
    };

    const int PLANNER_TO_FIRMWARE_LEG[LEG_COUNT] = {
        LEG_LEFT_FRONT - 1, LEG_LEFT_MIDDLE - 1, LEG_LEFT_BACK - 1,
        LEG_RIGHT_BACK - 1, LEG_RIGHT_MIDDLE - 1, LEG_RIGHT_FRONT - 1,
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

#define LEG_CALIBRATION(n) { \
    OFFSET_COXA_##n * LegMath::DEG_TO_RAD_F, OFFSET_FEMUR_##n * LegMath::DEG_TO_RAD_F, \
    OFFSET_TIBIA_##n * LegMath::DEG_TO_RAD_F, INVERT_COXA_##n, INVERT_FEMUR_##n, INVERT_TIBIA_##n }

    static const LegMath::Calibration DEFAULTS[LEG_COUNT] = {
        LEG_CALIBRATION(1), LEG_CALIBRATION(2), LEG_CALIBRATION(3),
        LEG_CALIBRATION(4), LEG_CALIBRATION(5), LEG_CALIBRATION(6),
    };

    LegMath::Calibration calibration[LEG_COUNT] = {
        LEG_CALIBRATION(1), LEG_CALIBRATION(2), LEG_CALIBRATION(3),
        LEG_CALIBRATION(4), LEG_CALIBRATION(5), LEG_CALIBRATION(6),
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
                Serial.println("Calibration: saved offsets are corrupt, using hardware.h");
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
        static const char* NAMES[3] = {"COXA", "FEMUR", "TIBIA"};
        out.println("//LEG SERVO ANGLE OFFSET");
        for(int j = 0; j < 3; j++){
            for(int l = 0; l < LEG_COUNT; l++){
                out.printf("#define OFFSET_%s_%d %.1f\n", NAMES[j],
                           l + 1, LegMath::offset(calibration[l], j) * LegMath::RAD_TO_DEG_F);
            }
            out.println();
        }
    }
}
