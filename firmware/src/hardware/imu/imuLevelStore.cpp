#include "imuLevelStore.h"
#include "imuLevel.h"
#include <Arduino.h>
#include <Preferences.h>
#include <string.h>

namespace ImuLevelStore {

    static const char* NVS_NAMESPACE = "heximu";
    static const char* NVS_UP = "levelUp";

    ImuFrame::Level load(){
        Preferences prefs;
        if(!prefs.begin(NVS_NAMESPACE, true)){
            return ImuFrame::Level();   // nothing saved yet
        }
        float up[3];
        bool read = prefs.getBytesLength(NVS_UP) == sizeof(up) && prefs.getBytes(NVS_UP, up, sizeof(up)) == sizeof(up);
        prefs.end();
        if(!read || !isfinite(up[0]) || !isfinite(up[1]) || !isfinite(up[2])){
            return ImuFrame::Level();
        }
        float n = sqrtf(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
        if(fabsf(n - 1) > 0.05f || acosf(fminf(1.0f, up[2] / n)) > ImuLevel::MAX_TILT){
            Serial.print("IMU: the saved level reference is wrong, not used\n");
            return ImuFrame::Level();
        }
        return ImuFrame::levelFrom(up);
    }

    bool save(const ImuFrame::Level& level){
        Preferences prefs;
        if(!prefs.begin(NVS_NAMESPACE, false)){
            return false;
        }
        bool written = prefs.putBytes(NVS_UP, level.up, sizeof(level.up)) == sizeof(level.up);
        // read it back: a write that "succeeded" once came back NOT_FOUND after a reboot (legConfig.cpp)
        float check[3];
        bool verified = written && prefs.getBytes(NVS_UP, check, sizeof(check)) == sizeof(check)
            && memcmp(check, level.up, sizeof(check)) == 0;
        prefs.end();
        return verified;
    }
}
