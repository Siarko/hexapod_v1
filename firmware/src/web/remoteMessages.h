#ifndef WEB_REMOTE_MESSAGES_H2S_H
#define WEB_REMOTE_MESSAGES_H2S_H

#include "../ui/description.h"
#include <math.h>
#include <stdio.h>
#include <ArduinoJson.h>
#include "remoteCommands.h"
#include "../diagnostics/health.h"
#include "../control/robotState.h"
#include "../hardware/imu/imuFrame.h"
#include "../hardware/imu/imuLevel.h"
#include "../control/tipGuard.h"
#include "../blackbox/state.h"
#include "../blackbox/record.h"
#include "serialUpload.h"
#include "link.h"
#include "../settings/settings.h"
#include "../control/gaitDriver.h"
#include "../gait/dance.h"
#include "../gait/gaitConfig.h"
#include "../gait/stickCommand.h"

/*
 * What the robot sends the remotes (cleanup F-PACKETS - they were packet objects with a String JSON): a message
 * {"type":..., "data":{...}} written into a buffer. Pure, host tested (test_remote_commands); docs/firmware.md Protocol.
 */
namespace Remote {

    /**
     * robotState: ~50 values in walk mode with the IMU (partsUs, blackbox, imu, imuCalibration). 48 until 2026-10-25:
     * the IMU's fields went over and ArduinoJson dropped the last ones without a word (caught by test_remote_commands)
     */
    typedef StaticJsonDocument<JSON_OBJECT_SIZE(96)> MessageDocument;

    /** The document as text into out. @return its length, 0 if it does not fit or the document overflowed */
    inline size_t write(const MessageDocument& doc, char* out, size_t size){
        if(doc.overflowed()){
            return 0;   // values were dropped - better nothing than a state that lies
        }
        size_t length = serializeJson(doc, out, size);
        return length + 1 < size ? length : 0;
    }

    /**
     * The version of the messages' format (robotState, telemetry, the commands) - sent in limits; a remote with another
     * one warns instead of misreading. Raise it with every change a remote could misread. 1: before 2026-10-25 (no
     * field); 2: the IMU's up vector (telemetry fields 27-29, robotState imu) - the simulator of that morning read it as
     * roll / pitch, 10 times too big and the roll reversed (user, 2026-10-25)
     */
    const int PROTOCOL_VERSION = 2;

    /**
     * event (since 2026-10-25, the remotes' live log): a black box event as it happens, recorded or not -
     * {"type":"event","data":{"ms":12345,"code":10,"a":1,"b":0,"text":"..."}}; code / a / b / text as the black box's
     * Event (record.h EventCode) - a remote describes it as it describes a recording's
     */
    inline size_t event(const Blackbox::Event& e, char* out, size_t size){
        MessageDocument doc;
        doc["type"] = "event";
        JsonObject data = doc.createNestedObject("data");
        data["ms"] = e.ms;
        data["code"] = e.code;
        data["a"] = e.a;
        data["b"] = e.b;
        data["text"] = (const char*)e.text;   // a pointer: written below, while e is still there
        return write(doc, out, size);
    }

    /** The OLED's buffer as a screen message carries it (SH1106 full buffer: 8 rows of 128 bytes, bit 0 = the top pixel) */
    const int SCREEN_WIDTH = 128, SCREEN_HEIGHT = 64, SCREEN_BYTES = SCREEN_WIDTH * SCREEN_HEIGHT / 8;
    /** Room for screenShot's text */
    const size_t SCREEN_TEXT = 4 * ((SCREEN_BYTES + 2) / 3) + 64;

    /**
     * screen {w, h, bits}: what the OLED shows, the answer to {"type":"screen"} (robot.py screen) - bits: base64 of the
     * buffer, row of tiles after row, each byte 8 pixels downwards (bit 0 the top one)
     */
    inline size_t screenShot(const uint8_t* buffer, char* out, size_t size){
        if(size < SCREEN_TEXT){
            return 0;
        }
        int n = snprintf(out, size, "{\"type\":\"screen\",\"data\":{\"w\":%d,\"h\":%d,\"bits\":\"", SCREEN_WIDTH, SCREEN_HEIGHT);
        n += SerialUpload::base64Encode(buffer, SCREEN_BYTES, out + n);
        n += snprintf(out + n, size - n, "\"}}");
        return n;
    }

    /**
     * ui {mode, kind, title, selected, editing, toast, total, asleep, rows:[{label, value, greyed}], truncated}: the OLED's top
     * screen as text, the answer to {"type":"ui"} (robot.py ui) - Ui::Description; rows that don't fit `size` are left
     * out from the end (truncated: true)
     */
    inline size_t uiState(const Ui::Description& d, const char* mode, char* out, size_t size){
        StaticJsonDocument<JSON_OBJECT_SIZE(2) + JSON_OBJECT_SIZE(10) + JSON_ARRAY_SIZE(Ui::Description::ROWS)
                           + Ui::Description::ROWS * JSON_OBJECT_SIZE(3)> doc;
        doc["type"] = "ui";
        JsonObject data = doc.createNestedObject("data");
        data["mode"] = mode;
        data["kind"] = d.kind;
        data["title"] = (const char*)d.title;   // pointers: d outlives the writing
        data["selected"] = d.selected;
        data["editing"] = d.editing;
        data["toast"] = (const char*)d.toast;
        data["total"] = d.total;
        if(d.asleep){
            data["asleep"] = true;
        }
        JsonArray rows = data.createNestedArray("rows");
        for(int i = 0; i < d.count; i++){
            JsonObject r = rows.createNestedObject();
            r["label"] = (const char*)d.label[i];
            r["value"] = (const char*)d.value[i];
            if(d.greyed[i]){
                r["greyed"] = true;
            }
        }
        // too long for the buffer: the last rows left out (marked)
        while(rows.size() > 0 && measureJson(doc) >= size){
            rows.remove(rows.size() - 1);
            data["truncated"] = true;
        }
        size_t n = serializeJson(doc, out, size);
        return doc.overflowed() || n >= size ? 0 : n;
    }

    /** The settings as {key: value} (the NVS keys of Settings::spec; wifiMode by name, texts, numbers); secrets: the passwords too */
    inline void fillSettingsValues(JsonObject values, const Settings::Values& v, bool secrets){
        for(int i = 0; i < Settings::FIELD_COUNT; i++){
            Settings::Field f = (Settings::Field)i;
            const Settings::Spec& s = Settings::spec(f);
            if(s.secret && !secrets){
                continue;
            }
            const void* value = Settings::fieldOf(v, f);
            if(f == Settings::WIFI_MODE){
                values[s.key] = Settings::wifiModeName(v.wifiMode);
            }else if(s.kind == Settings::TEXT){
                values[s.key] = (const char*)value;
            }else{
                values[s.key] = s.kind == Settings::U16 ? *(const uint16_t*)value : *(const uint8_t*)value;
            }
        }
    }

    /**
     * A configuration export: {format: "hexapod-config", version: 1, settings: {every setting, the passwords too}} -
     * the file robot.py settings export writes to the SD card (edit it on a computer, import it back). More sections
     * (servo calibration...) may come with later versions
     */
    inline size_t configExport(const Settings::Values& v, char* out, size_t size){
        MessageDocument doc;
        doc["format"] = CONFIG_FORMAT;
        doc["version"] = CONFIG_VERSION;
        fillSettingsValues(doc.createNestedObject("settings"), v, true);
        if(doc.overflowed()){
            return 0;
        }
        size_t n = serializeJsonPretty(doc, out, size);
        return n >= size ? 0 : n;
    }

    /** settingsExports {names: [...]}: the exports on the SD card (without .json) */
    inline size_t configList(const char* const* names, int count, char* out, size_t size){
        MessageDocument doc;
        doc["type"] = "settingsExports";
        JsonArray list = doc.createNestedObject("data").createNestedArray("names");
        for(int i = 0; i < count; i++){
            list.add(names[i]);
        }
        return write(doc, out, size);
    }

    /** settingsExportResult {ok, name, error}: the answer to settingsExport */
    inline size_t configExportResult(bool ok, const char* name, const char* error, char* out, size_t size){
        MessageDocument doc;
        doc["type"] = "settingsExportResult";
        JsonObject data = doc.createNestedObject("data");
        data["ok"] = ok;
        data["name"] = name;
        data["error"] = error;
        return write(doc, out, size);
    }

    /**
     * settings {values:{<the NVS keys of Settings::spec>}, secrets, editable, reason, link:{state, name, ip, host, rssi}},
     * the answer to settingsGet / after a settingsSet: wifiMode "hotspot" | "wifi" | "bluetooth" | "disabled", texts as strings, the
     * rest numbers;
     * the passwords (secret fields) only when `secrets` (the client holds the control token)
     * @param notEditable why settingsSet is refused now (nullptr = it is accepted)
     */
    inline size_t settingsMessage(const Settings::Values& v, bool secrets, const char* notEditable, const Link::Status& link,
                                  char* out, size_t size){
        MessageDocument doc;
        doc["type"] = "settings";
        JsonObject data = doc.createNestedObject("data");
        fillSettingsValues(data.createNestedObject("values"), v, secrets);
        data["secrets"] = secrets;
        data["editable"] = notEditable == nullptr;
        data["reason"] = notEditable != nullptr ? notEditable : "";
        JsonObject l = data.createNestedObject("link");
        l["state"] = Link::stateName(link.state);
        l["name"] = link.name;
        l["ip"] = link.ip;
        l["host"] = link.host;
        l["rssi"] = link.rssi;
        return write(doc, out, size);
    }

    /**
     * settingsResult {ok, key, error, wifiRestart, boardRestart}: the answer to settingsSet (key / error: what was refused
     * and why; boardRestart: Bluetooth on either side of the change - the board restarts in ~1.5 s)
     */
    inline size_t settingsResult(bool ok, const char* key, const char* error, bool wifiRestart, char* out, size_t size,
                                 bool boardRestart = false){
        MessageDocument doc;
        doc["type"] = "settingsResult";
        JsonObject data = doc.createNestedObject("data");
        data["ok"] = ok;
        data["key"] = key != nullptr ? key : "";
        data["error"] = error != nullptr ? error : "";
        data["wifiRestart"] = wifiRestart;
        data["boardRestart"] = boardRestart;
        return write(doc, out, size);
    }

    /** wifiScan {state: "done" | "failed", networks:[{name, rssi, secured}]} - strongest first */
    inline size_t wifiScanMessage(const Link::ScanResults& r, char* out, size_t size){
        MessageDocument doc;
        doc["type"] = "wifiScan";
        JsonObject data = doc.createNestedObject("data");
        data["state"] = r.state == Link::SCAN_DONE ? "done" : "failed";
        JsonArray networks = data.createNestedArray("networks");
        for(int i = 0; i < r.count; i++){
            JsonObject n = networks.createNestedObject();
            n["name"] = r.networks[i].name;
            n["rssi"] = r.networks[i].rssi;
            n["secured"] = r.networks[i].secured;
        }
        return write(doc, out, size);
    }

    /** tokenInfo {token}: 1 = this client holds the control token, 0 = another one, -1 = nobody */
    inline size_t tokenInfo(int view, char* out, size_t size){
        MessageDocument doc;
        doc["type"] = "tokenInfo";
        doc["data"]["token"] = view;
        return write(doc, out, size);
    }

    /**
     * limits, once per remote (on connecting / its hello) - the ranges the robot applies, so the remotes don't hard-code
     * them (cleanup X-CONST): {"type":"limits","data":{"axis":100,"deadzone":5,"speed":[20,160],"stepHeight":[10,40],
     * "tempo":[60,160,120],"yawRate":0.6,"heightRate":20,"tilt":20,"height":[20,120],"quadHeight":[40,75],"quadTilt":5,
     * "protocol":2}} - protocol: PROTOCOL_VERSION
     * speed: the remote's maxSpeed range, mm/s (at full stick); stepHeight: its foot lift range, mm; tempo: DANCE bpm
     * range and the default; yawRate: rad/s at full left x; heightRate: mm/s at full right y; tilt: degrees at full stick
     * in the stick mode TILT; height: the body's range standing (rest .. max), quadHeight: on four legs, mm; quadTilt: the
     * tilt on four legs while walking, degrees (more is scaled down to it)
     */
    inline size_t limits(char* out, size_t size){
        typedef Gait::StickCommand Stick;
        const Gait::GaitConfig config;
        MessageDocument doc;
        doc["type"] = "limits";
        JsonObject data = doc.createNestedObject("data");
        data["protocol"] = PROTOCOL_VERSION;
        data["axis"] = (int)Stick::AXIS_MAX;   // a copy: a static const int bound by reference needs a definition
        data["deadzone"] = (int)Stick::DEADZONE;
        JsonArray speed = data.createNestedArray("speed");
        speed.add(Stick::MIN_SPEED_LIMIT);
        speed.add(Stick::MAX_SPEED);
        JsonArray step = data.createNestedArray("stepHeight");
        step.add(GaitDriver::MIN_STEP_HEIGHT);
        step.add(GaitDriver::MAX_STEP_HEIGHT);
        JsonArray tempo = data.createNestedArray("tempo");
        tempo.add(Gait::Dance::MIN_BPM);
        tempo.add(Gait::Dance::MAX_BPM);
        tempo.add(GaitDriver::DEFAULT_TEMPO);
        data["yawRate"] = Stick::MAX_YAW_RATE;
        data["heightRate"] = Stick::MAX_HEIGHT_RATE;
        data["tilt"] = lroundf(Stick::MAX_TILT * (float)(180 / M_PI));
        JsonArray height = data.createNestedArray("height");
        height.add(config.restHeight);
        height.add(config.maxBodyHeight);
        JsonArray quad = data.createNestedArray("quadHeight");
        quad.add(config.quadMinHeight);
        quad.add(config.quadMaxHeight);
        data["quadTilt"] = lroundf(config.quadWalkTilt * (float)(180 / M_PI));
        return write(doc, out, size);
    }

    /**
     * robotState, every Control::STATE_PERIOD_MS:
     * {"type":"robotState","data":{"mode":"walk","accepts":true,"posture":"standing","height":50.0,...}}
     * mode: menu / walkStarting / walk / manualStarting / manual / calibration / servoTest; accepts: the sticks and
     * STAND UP / LIE DOWN work (walk mode, gait started); posture: resting / standingUp / standing / lyingDown (walk
     * mode only); stepHeight / maxStepHeight: foot lift now and the highest possible at this height (walk mode);
     * governor: the speed governor's share of the command (walk mode; 1 = not limited); roll / pitch: the body tilt,
     * degrees (walk mode; roll > 0 = the right side down, pitch > 0 = the front up); battery: volts or null if
     * unknown; partsUs: longest battery read, board UI, gait planner, servo writes, display drawing, display send
     * (I2C) over the last display frame (17 ticks), microseconds; blackbox: {state: noCard / idle / recording /
     * failed, file, kb, dropped, marks, errors}; heapKb: free heap; heapLargestKb: its largest block (once a second); cpu: [core 0, core 1] load over the last second, %
     * (since 2026-10-25, the simulator's stats panel); controller: "serial" / "simulator" / "app" / "none";
     * imu (since 2026-10-25, null without a reading): {up: the up vector in the body frame (any orientation), tilt: from
     * vertical 0..180 deg, state: upright / tipped (> 45 deg) / upsideDown (> 90), roll, pitch (deg, as roll / pitch -
     * only up to 60 deg of tilt), yawRate (deg/s, > 0 = to the left), level: a level reference is in use,
     * levelAuto: it is this power on's automatic one (not stored)}; imuCalibration.auto: the automatic one;
     * levelling {roll, pitch: the correction (deg - the slope's and the sag's opposite), limited: the slope beyond
     * range, frozen: no usable IMU,
     * slopeRoll / slopePitch: the floor's slope it measures, deg - the gait's stability checks use it}
     * while LEVEL is on;
     * servosOff {reason: tipped / tiltNotHeld, angle: deg}: the servos were cut (Control::TipGuard) - until walk /
     * manual is picked again;
     * imuCalibration {state: measuring / done / failed, reason: notLying / moving / notFlat / noImu / notSaved} after
     * an imuLevel request; partsUs since 2026-10-25 also the IMU read.
     */
    inline size_t robotState(const Control::RobotState& state, const char* controller, char* out, size_t size){
        // numbers as short text (a float goes out as 7.599999905): serialized() keeps a pointer - these live until
        // the document is written
        struct Text{
            char height[12], speedScale[12], governor[12], roll[12], pitch[12], stepHeight[12], maxStepHeight[12],
                battery[12], batteryMin[12], loopMs[12], imuRoll[12], imuPitch[12], imuYawRate[12], imuTilt[12],
                imuUp[3][12], levelRoll[12], levelPitch[12], slopeRoll[12], slopePitch[12];
        } text;
        auto number = [](char* buffer, float value, int decimals){
            snprintf(buffer, 12, "%.*f", decimals, value);
            return serialized((const char*)buffer);
        };
        const float degrees = (float)(180 / M_PI);
        MessageDocument doc;
        doc["type"] = "robotState";
        JsonObject data = doc.createNestedObject("data");
        data["mode"] = Control::modeName(state.mode);
        data["accepts"] = Control::acceptsRemote(state);
        data["controller"] = controller;
        if(state.mode == BoardMode::WALK_STARTING || state.mode == BoardMode::MANUAL_STARTING){
            data["startsInMs"] = state.walkStartsInMs;
        }
        if(state.mode == BoardMode::WALK){
            data["gaitStarted"] = state.gaitStarted;
            data["posture"] = Control::postureName(state.posture);
            data["quadruped"] = state.quadruped;
            data["dancing"] = state.dancing;
            data["height"] = number(text.height, state.bodyHeight, 1);
            data["speedScale"] = number(text.speedScale, state.speedScale, 2);
            data["governor"] = number(text.governor, state.governorScale, 2);
            data["roll"] = number(text.roll, state.roll * degrees, 1);
            data["pitch"] = number(text.pitch, state.pitch * degrees, 1);
            data["stepHeight"] = number(text.stepHeight, state.stepHeight, 0);
            data["maxStepHeight"] = number(text.maxStepHeight, state.maxStepHeight, 0);
            data["control"] = state.controlFresh;
        }
        if(state.mode == BoardMode::MANUAL){
            data["holding"] = state.manualHolding;  // false while the legs are still being posed
            data["control"] = state.controlFresh;   // the remote's pose is fresh
        }
        if(state.batteryValid){
            data["battery"] = number(text.battery, state.batteryVolts, 2);
            data["batteryMin"] = number(text.batteryMin, state.batteryMinVolts, 2);
            data["batteryLow"] = state.batteryLow;
        }else{
            data["battery"] = nullptr;
        }
        data["loopMs"] = number(text.loopMs, state.loopMaxMs, 1);
        data["overruns"] = state.overruns;
        JsonArray parts = data.createNestedArray("partsUs");
        for(int i = 0; i < Control::PART_COUNT; i++){
            parts.add(state.partsUs[i]);
        }
        JsonObject blackbox = data.createNestedObject("blackbox");
        blackbox["state"] = Blackbox::stateName((Blackbox::State)state.blackboxState);
        blackbox["file"] = state.blackboxSession;
        blackbox["kb"] = state.blackboxBytes / 1024;
        blackbox["dropped"] = state.blackboxDropped;
        blackbox["marks"] = state.blackboxMarks;
        blackbox["errors"] = state.blackboxErrors;
        data["heapKb"] = state.freeHeap / 1024;
        data["heapLargestKb"] = state.heapLargest / 1024;
        data["heap8Kb"] = state.heap8 / 1024;
        data["heapMinKb"] = state.heapMin / 1024;
        data["heapFails"] = state.heapFails;
        if(state.heapFails > 0){
            data["heapFailMax"] = state.heapFailMax;
        }
        data["uptimeS"] = state.uptimeS;
        data["serialDropped"] = state.serialDropped;
        JsonArray stacks = data.createNestedArray("stackFreeB");   // loop, web, blackbox, asyncTcp, imu; -1 = none
        for(int i = 0; i < 5; i++){
            stacks.add(state.stackFree[i] == 0xFFFF ? -1 : (int)state.stackFree[i]);
        }
        if(state.problems != 0){
            JsonArray problems = data.createNestedArray("problems");
            for(int p = 0; p < Health::PROBLEM_COUNT; p++){
                if(state.problems & (1u << p)){
                    problems.add(Health::code((Health::Problem)p));
                }
            }
        }
        JsonArray cpu = data.createNestedArray("cpu");   // each core's load over the last second, %
        cpu.add(100 - state.idle[0] / 10);
        cpu.add(100 - state.idle[1] / 10);
        if(state.imuValid){
            JsonObject imu = data.createNestedObject("imu");
            JsonArray up = imu.createNestedArray("up");
            for(int i = 0; i < 3; i++){
                up.add(number(text.imuUp[i], state.imuUp[i], 4));
            }
            imu["tilt"] = number(text.imuTilt, state.imuTilt * degrees, 1);
            imu["state"] = ImuFrame::stateName((ImuFrame::State)state.imuState);
            if(state.imuUsable){
                imu["roll"] = number(text.imuRoll, state.imuRoll * degrees, 2);
                imu["pitch"] = number(text.imuPitch, state.imuPitch * degrees, 2);
            }
            imu["yawRate"] = number(text.imuYawRate, state.imuYawRate * degrees, 1);
            imu["level"] = state.imuLevel;
            if(state.imuLevelAuto){
                imu["levelAuto"] = true;   // this power on's automatic reference (not stored)
            }
        }else{
            data["imu"] = nullptr;
        }
        if(state.levelOn){
            JsonObject level = data.createNestedObject("levelling");
            level["roll"] = number(text.levelRoll, state.levelRoll * degrees, 1);
            level["pitch"] = number(text.levelPitch, state.levelPitch * degrees, 1);
            level["limited"] = state.levelLimited;
            level["frozen"] = state.levelFrozen;
            level["slopeRoll"] = number(text.slopeRoll, state.levelSlopeRoll * degrees, 1);
            level["slopePitch"] = number(text.slopePitch, state.levelSlopePitch * degrees, 1);
        }
        if(state.servosOff != 0){
            JsonObject off = data.createNestedObject("servosOff");
            off["reason"] = Control::TipGuard::reasonName((Control::TipGuard::Reason)state.servosOff);
            off["angle"] = lroundf(state.servosOffAngle * degrees);
        }
        if(state.imuCalState != ImuLevel::IDLE){
            JsonObject cal = data.createNestedObject("imuCalibration");
            cal["state"] = ImuLevel::stateName((ImuLevel::State)state.imuCalState);
            cal["auto"] = state.imuCalAuto;
            if(state.imuCalReason != ImuLevel::NONE){
                cal["reason"] = ImuLevel::reasonName((ImuLevel::Reason)state.imuCalReason);
            }
        }
        return write(doc, out, size);
    }
}

#endif
