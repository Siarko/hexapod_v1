#ifndef WEB_REMOTE_COMMANDS_H2S_H
#define WEB_REMOTE_COMMANDS_H2S_H

#include <math.h>
#include <stdint.h>
#include <string.h>
#include <ArduinoJson.h>
#include "../control/command.h"
#include "../control/wireUnits.h"
#include "../control/manualPose.h"
#include "../diagnostics/boardMode.h"
#include "../diagnostics/buttonEvents.h"
#include "../settings/settings.h"

/*
 * The commands a remote sends (cleanup F-PACKETS - they were long-lived packet objects doubling as parse buffers):
 * the `data` object of a message -> the plain values the control loop gets through its mailboxes. Pure, host tested
 * (test_remote_commands); docs/firmware.md Protocol.
 */
namespace Remote {

    /** Message types the control token guards (Websocket: a command takes a free token, another holder's is ignored) */
    const char* const CONTROL_UPDATE = "controlUpdate";
    const char* const SET_MODE = "setMode";
    const char* const MANUAL_POSE = "manualPose";
    /** imuLevel {} (controlling client): calibrate the IMU's level reference - the robot lying on a level floor */
    const char* const IMU_LEVEL = "imuLevel";
    /**
     * button {button: up | down | left | right | press | longPress} (controlling client): as if the on-board joystick
     * was used - to drive the OLED's screens from a computer (robot.py press; with `screen` to see them)
     */
    const char* const BUTTON = "button";

    /**
     * controlUpdate {joyLeft:{x,y}, joyRight:{x,y}, maxSpeed, stepHeight, active, tilt, quadruped, dance, tempo, time,
     * level}:
     * missing = 0 / false (older remotes); axes clamped (Control::fromPacket)
     * @param remoteTimeMs out: the remote's Unix time, ms (0 = not sent) - the black box's clock
     */
    inline Control::Command parseControlUpdate(JsonObjectConst data, uint32_t nowMs, int64_t& remoteTimeMs){
        remoteTimeMs = data["time"].as<long long>();
        Control::Command command = Control::fromPacket(
            data["joyLeft"]["x"], data["joyLeft"]["y"], data["joyRight"]["x"], data["joyRight"]["y"], nowMs,
            data["maxSpeed"] | 0, data["active"] | false, data["stepHeight"] | 0, data["tilt"] | false,
            data["quadruped"] | false, data["dance"] | false, data["tempo"] | 0);
        command.level = data["level"] | false;
        return command;
    }

    /** setMode {mode: walk | manual | menu}. @return false: an unknown mode (ignored) */
    inline bool parseSetMode(JsonObjectConst data, BoardMode::Mode& mode){
        const char* name = data["mode"] | "";
        if(strcmp(name, "walk") == 0){
            mode = BoardMode::WALK;
        }else if(strcmp(name, "manual") == 0){
            mode = BoardMode::MANUAL;
        }else if(strcmp(name, "menu") == 0){
            mode = BoardMode::MENU;
        }else{
            return false;
        }
        return true;
    }

    /**
     * settingsSet {values:{key: value, ...}} - any subset of the settings (the NVS keys of Settings::spec; wifiMode
     * "hotspot" | "wifi" | "bluetooth" | "disabled", texts as strings, the rest whole numbers). All or nothing: v changes only if every value is
     * known, of the right type and valid.
     * @param badKey, error out: the first refused key ("" when the message itself is wrong) and why
     */
    inline bool parseSettingsValues(JsonObjectConst values, Settings::Values& v, const char*& badKey, const char*& error);

    inline bool parseSettingsSet(JsonObjectConst data, Settings::Values& v, const char*& badKey, const char*& error){
        return parseSettingsValues(data["values"], v, badKey, error);
    }

    /**
     * The settings' values {key: value, ...} (settingsSet's values, a configuration export's settings): any subset, all
     * or nothing - v changes only if every value is known, of the right type and valid
     */
    inline bool parseSettingsValues(JsonObjectConst values, Settings::Values& v, const char*& badKey, const char*& error){
        badKey = "";
        if(values.isNull()){
            error = "no values";
            return false;
        }
        Settings::Values next = v;
        for(JsonPairConst kv : values){
            badKey = kv.key().c_str();
            Settings::Field f = Settings::fieldByKey(badKey);
            if(f == Settings::FIELD_COUNT){
                error = "unknown setting";
                return false;
            }
            const Settings::Spec& s = Settings::spec(f);
            JsonVariantConst value = kv.value();
            if(f == Settings::WIFI_MODE){
                int mode = Settings::wifiModeByName(value | "");
                if(mode < 0){
                    error = Settings::rule(f);
                    return false;
                }
                next.wifiMode = (uint8_t)mode;
                continue;
            }
            if(s.kind == Settings::TEXT){
                if(!value.is<const char*>() || strlen(value.as<const char*>()) >= s.size){
                    error = Settings::rule(f);
                    return false;
                }
                strcpy((char*)Settings::fieldOf(next, f), value.as<const char*>());
            }else{
                long n = value.is<long>() ? value.as<long>() : -1;
                long max = s.kind == Settings::U16 ? 65535 : 255;
                if(!value.is<long>() || n < 0 || n > max){
                    error = Settings::rule(f);
                    return false;
                }
                if(s.kind == Settings::U16){
                    *(uint16_t*)Settings::fieldOf(next, f) = (uint16_t)n;
                }else{
                    *(uint8_t*)Settings::fieldOf(next, f) = (uint8_t)n;
                }
            }
            if(!Settings::valid(next, f)){
                error = Settings::rule(f);
                return false;
            }
        }
        if(next.wifiMode == Settings::WIFI_NETWORK && next.networkName[0] == 0){
            badKey = "netName";
            error = "network mode needs a network name";
            return false;
        }
        badKey = "";
        error = "";
        v = next;
        return true;
    }

    /** button {button}. @return false: an unknown button (ignored) */
    inline bool parseButton(JsonObjectConst data, Buttons::Button& button){
        static const char* const NAMES[] = {"press", "up", "down", "left", "right", "longPress"};
        const char* name = data["button"] | "";
        for(int i = 0; i < 6; i++){
            if(strcmp(name, NAMES[i]) == 0){
                button = (Buttons::Button)(Buttons::PRESS + i);
                return true;
            }
        }
        return false;
    }

    /**
     * manualPose {joints:[j0..j17]}: geometric joint angles of the planner legs in 0.1 deg (like the telemetry) -> rad.
     * @return false: not all 18 (ignored)
     */
    inline bool parseManualPose(JsonObjectConst data, uint32_t nowMs, Manual::Pose& pose){
        JsonArrayConst list = data["joints"].as<JsonArrayConst>();
        if(list.isNull() || list.size() != Manual::POSE_JOINTS){
            return false;
        }
        for(int j = 0; j < Manual::POSE_JOINTS; j++){
            pose.joints[j] = (list[j] | 0) * WireFormat::RADIANS_PER_TENTH;
        }
        pose.receivedMs = nowMs;
        return true;
    }

    /** A configuration export's format (the file on the SD card: /config/<name>.json) */
    const char* const CONFIG_FORMAT = "hexapod-config";
    const int CONFIG_VERSION = 1;
    /** The directory of the exports */
    const char* const CONFIG_DIR = "/config";

    /** An export's name: 1-24 of A-Z a-z 0-9 _ - (a file name on any card, no path) */
    inline bool validConfigName(const char* name){
        size_t n = name != nullptr ? strlen(name) : 0;
        if(n == 0 || n > 24){
            return false;
        }
        for(size_t i = 0; i < n; i++){
            char c = name[i];
            if(!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')){
                return false;
            }
        }
        return true;
    }

    /**
     * An export read back -> v (the settings it has over the current ones in v; all or nothing).
     * @return false: error says why (not an export, a newer version, a bad value: badKey)
     */
    inline bool configImport(const char* text, Settings::Values& v, const char*& badKey, const char*& error){
        badKey = "";
        StaticJsonDocument<JSON_OBJECT_SIZE(4) + JSON_OBJECT_SIZE(Settings::FIELD_COUNT + 4) + 512> doc;
        if(deserializeJson(doc, text) != DeserializationError::Ok){
            error = "not JSON (or too big)";
            return false;
        }
        if(strcmp(doc["format"] | "", CONFIG_FORMAT) != 0){
            error = "not a hexapod configuration";
            return false;
        }
        if((doc["version"] | 0) < 1 || (doc["version"] | 0) > CONFIG_VERSION){
            error = "made by a newer firmware";
            return false;
        }
        return parseSettingsValues(doc["settings"].as<JsonObjectConst>(), v, badKey, error);
    }

}

#endif
