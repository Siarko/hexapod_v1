#include "gaitBench.h"
#include <Arduino.h>
#include <FS.h>
#include "../hardware/sdCard.h"
#include "../gait/gaitPlanner.h"
#include "../gait/dance.h"
#include "../gait/gaitProfile.h"
#include "../control/gaitDriver.h"
#include "../blackbox/record.h"
#include "boardMode.h"
#include "../hardware/boardConfig.h"
#include "../hardware/legConfig.h"
#include <new>

namespace GaitBench {

    static const char* TRACE = "/gait/trace.csv";
    static const float DT = 0.02f;

    using namespace Gait;

    static LegKinematics kinematics(RobotGeometry::COXA_LENGTH, RobotGeometry::FEMUR_LENGTH, RobotGeometry::TIBIA_LENGTH);
    static JointLimits limits[RobotGeometry::LEG_COUNT];
    static GaitPlanner planner(kinematics, RobotGeometry::LEGS, limits, RobotGeometry::LEG_COUNT);
    static Dance dance;
    /** Fields of a T row (GaitTraceExport.java): T, command 4, pose 6, scales 3, masks 2, feet 18, neutral points 18 */
    static const int T_FIELDS = 52;
    static const int SWING_FIELD = 14, FEET_FIELD = 16;

    /** R / Z: a new planner like the Java export (default tuning) - in place, it is too big for the stack */
    static void newPlanner(){
        planner.~GaitPlanner();
        new (&planner) GaitPlanner(kinematics, RobotGeometry::LEGS, limits, RobotGeometry::LEG_COUNT);
        dance = Dance();
    }

    static void tune(const char* name, float value){
        if(strcmp(name, "maxJointSpeed") == 0) planner.getConfig().maxJointSpeed = value;
        else if(strcmp(name, "governorK") == 0) planner.setGovernorK(value);
        else if(strcmp(name, "minStanceKnee") == 0) planner.getConfig().minStanceKnee = value;
        else if(strcmp(name, "maxCenteredStepOffset") == 0) planner.getConfig().maxCenteredStepOffset = value;
        else if(strcmp(name, "stepHeight") == 0) planner.getConfig().stepHeight = value;
        else if(strcmp(name, "restHeight") == 0) planner.getConfig().restHeight = value;
    }

    static const char* REPLAY = "/gait/replay.hbb";

    /** Tick times in 100 us bins up to 40 ms (the last: longer) - the percentiles */
    static const int BINS = 401;

    static int percentileUs(const uint32_t* bins, int ticks, int percent){
        int64_t wanted = (int64_t)ticks * percent / 100, seen = 0;
        for(int b = 0; b < BINS; b++){
            seen += bins[b];
            if(seen > wanted){
                return b * 100 + 100;
            }
        }
        return BINS * 100;
    }

    /**
     * A black box recording's walk ticks through GaitDriver as on the robot: the remote's command of each tick (sticks,
     * speed, step height, ON/OFF, 4 LEGS, TILT, DANCE - the tempo is not recorded: the default), the calibration from
     * its header. Each tick timed; the replay compared with the recording (posture, body height and position) - the
     * planner is deterministic, so it should follow the robot's own run. With GAIT_PROFILE: the section report too.
     */
    static bool replayBlackbox(){
        File file = SdCard::fs().open(REPLAY);
        if(!file){
            return false;
        }
        Blackbox::Header header;
        if(file.read((uint8_t*)&header, sizeof(header)) != sizeof(header) || memcmp(header.magic, Blackbox::MAGIC, 8) != 0
                || header.recordSize != Blackbox::RECORD_SIZE){
            Serial.printf("GAIT BENCH: %s is not a format 4 black box recording\n", REPLAY);
            file.close();
            return true;
        }
        static LegMath::Calibration calibration[RobotGeometry::LEG_COUNT];
        static int firmwareLeg[RobotGeometry::LEG_COUNT];
        for(int i = 0; i < RobotGeometry::LEG_COUNT; i++){
            int leg = header.firmwareLeg[i];
            firmwareLeg[i] = leg;
            calibration[leg].coxaOffset = header.offsetDeg[i * 3] * DEG_TO_RAD;
            calibration[leg].femurOffset = header.offsetDeg[i * 3 + 1] * DEG_TO_RAD;
            calibration[leg].tibiaOffset = header.offsetDeg[i * 3 + 2] * DEG_TO_RAD;
            calibration[leg].coxaInverted = header.inverted[i * 3];
            calibration[leg].femurInverted = header.inverted[i * 3 + 1];
            calibration[leg].tibiaInverted = header.inverted[i * 3 + 2];
        }
        // on the heap: the bench's own planner and the firmware's driver already fill the static RAM
        GaitDriver::Driver& driver = *new GaitDriver::Driver(LegConfig::SERVO_IDS, calibration, firmwareLeg,
                                                             Board::BODY_REST_HEIGHT, Board::BODY_STAND_HEIGHT);
        uint32_t* bins = new uint32_t[BINS]();
        Serial.printf("GAIT BENCH: replaying %s (session %u)...\n", REPLAY, (unsigned)header.session);
        int ids[GaitDriver::MAX_COMMANDS];
        float angles[GaitDriver::MAX_COMMANDS];
        uint8_t record[Blackbox::RECORD_SIZE];
        int ticks = 0, runs = 0, postureMismatches = 0;
        float maxHeightDiff = 0, maxPositionDiff = 0;
        uint64_t totalUs = 0;
        uint32_t worstUs = 0, worstMs = 0;
        bool walking = false;
#ifdef GAIT_PROFILE
        Gait::Profile::clear();
#endif
        while(file.read(record, sizeof(record)) == sizeof(record)){
            if(record[0] != Blackbox::TICK){
                continue;
            }
            const Blackbox::Tick& t = *(const Blackbox::Tick*)record;
            if(t.mode != BoardMode::WALK){
                walking = false;
                continue;
            }
            if(!walking){
                walking = true;
                driver.begin();
                runs++;
            }
            Control::Command command;
            command.leftX = t.sticks[0];
            command.leftY = t.sticks[1];
            command.rightX = t.sticks[2];
            command.rightY = t.sticks[3];
            command.maxSpeed = t.maxSpeed;
            command.stepHeight = t.stepHeight;
            command.active = (t.flags & Blackbox::FLAG_ACTIVE) != 0;
            command.quadruped = (t.flags & Blackbox::FLAG_QUADRUPED) != 0;
            command.dance = (t.flags & Blackbox::FLAG_DANCE) != 0;
            command.tilt = (t.flags2 & Blackbox::FLAG2_TILT) != 0;
            command.receivedMs = t.ms;
            bool fresh = (t.flags & Blackbox::FLAG_COMMAND_FRESH) != 0;
            uint32_t start = micros();
            driver.tick(command, fresh, DT, t.ms, ids, angles);
            uint32_t us = micros() - start;
            bins[us / 100 < BINS ? us / 100 : BINS - 1]++;
            ticks++;
            totalUs += us;
            if(us > worstUs){
                worstUs = us;
                worstMs = t.ms;
            }
            const GaitPlanner& p = driver.getPlanner();
            if((int)p.getPosture() != t.posture){
                postureMismatches++;
            }
            maxHeightDiff = fmaxf(maxHeightDiff, fabsf(p.getPose().z - t.pose[2]));
            maxPositionDiff = fmaxf(maxPositionDiff, hypotf(p.getPose().x - t.pose[0], p.getPose().y - t.pose[1]));
            if(ticks % 2000 == 0){
                Serial.printf("GAIT BENCH: %d ticks...\n", ticks);
            }
        }
        file.close();
        int over10 = 0, over15 = 0, over20 = 0;
        for(int b = 0; b < BINS; b++){
            over10 += b >= 100 ? bins[b] : 0;
            over15 += b >= 150 ? bins[b] : 0;
            over20 += b >= 200 ? bins[b] : 0;
        }
        Serial.printf("GAIT BENCH: replay %d walk ticks in %d runs; GaitDriver tick mean %.0f us, p50 %u, p90 %u, p99 %u, "
                      "worst %u us (at %u ms); over 10 / 15 / 20 ms: %d / %d / %d\n", ticks, runs,
                      ticks ? (double)totalUs / ticks : 0.0, percentileUs(bins, ticks, 50), percentileUs(bins, ticks, 90),
                      percentileUs(bins, ticks, 99), (unsigned)worstUs, (unsigned)worstMs, over10, over15, over20);
        Serial.printf("GAIT BENCH: replay vs recording: posture differs in %d ticks, body height up to %.2f mm, "
                      "position up to %.2f mm apart\n", postureMismatches, maxHeightDiff, maxPositionDiff);
#ifdef GAIT_PROFILE
        Gait::Profile::report([](const char* line, void*){ Serial.print(line); }, nullptr);
#endif
        return true;
    }

    void run(){
        if(replayBlackbox()){
            return;
        }
        for(int i = 0; i < RobotGeometry::LEG_COUNT; i++){
            limits[i] = simulatorLimits(RobotGeometry::LEGS[i]);
        }
        File file = SdCard::fs().open(TRACE);
        if(!file){
            Serial.printf("GAIT BENCH: %s not found - upload it: tools/sd.py put test/test_gait/trace.csv %s\n", TRACE, TRACE);
            return;
        }
        Serial.print("GAIT BENCH: replaying the Java trace...\n");
        static char line[1024];
        char* fields[64];
        int ticks = 0, phaseMismatches = 0, firstMismatch = -1, resets = 0;
        uint32_t worstUs = 0;
        uint64_t totalUs = 0;
        float maxDiffBeforeMismatch = 0;
        float maxDiff = 0;
        // per run (between resets): the worst tick, whether the body was tilted then, ticks over 10 ms
        uint32_t runWorstUs = 0;
        int runWorstTick = 0, runSlow = 0, runStart = 0;
        bool runWorstTilted = false;
        auto endRun = [&](){
            if(resets > 0 && ticks > runStart){
                Serial.printf("GAIT BENCH: run %d (ticks %d..%d): worst %u us at tick %d%s, %d ticks over 10 ms\n",
                              resets, runStart + 1, ticks, (unsigned)runWorstUs, runWorstTick,
                              runWorstTilted ? " (tilted)" : "", runSlow);
            }
            runWorstUs = 0;
            runSlow = 0;
            runStart = ticks;
        };
        while(file.available()){
            size_t length = file.readBytesUntil('\n', line, sizeof(line) - 1);
            line[length] = 0;
            if(length == 0 || line[0] == '#'){
                continue;
            }
            int n = 0;
            for(char* token = strtok(line, ",\r"); token != nullptr && n < 64; token = strtok(nullptr, ",\r")){
                fields[n++] = token;
            }
            char kind = fields[0][0];
            if(kind == 'R' || kind == 'Z' || kind == 'r' || kind == 'z'){
                endRun();
                if(kind == 'R' || kind == 'Z'){
                    newPlanner();
                }
                if(kind == 'R' || kind == 'r'){
                    planner.reset(strtof(fields[1], nullptr));
                }else{
                    planner.resetResting();
                    dance.restart();
                }
                resets++;
                continue;
            }
            switch(kind){
                case 'U': planner.standUp(strtof(fields[1], nullptr)); continue;
                case 'D': planner.lieDown(); continue;
                case 'B': planner.setBodyTilt(strtof(fields[1], nullptr), strtof(fields[2], nullptr)); continue;
                case 'Q': planner.setQuadruped(atoi(fields[1]) != 0); continue;
                case 'C': tune(fields[1], strtof(fields[2], nullptr)); continue;
                case 'H': continue;   // maxStepHeight: the native test checks it
                case 'L': continue;   // other servo travel: not applied here (timing only; the native test checks them)
                case 'N':
                    dance.tick(planner, RobotGeometry::LEGS, DT, strtof(fields[1], nullptr),
                               planner.getPose().roll / planner.getConfig().maxTilt);
                    continue;
                case 'S': Dance::stop(planner); dance.restart(); continue;
                default: break;
            }
            if(n != T_FIELDS){
                Serial.printf("GAIT BENCH: malformed line (%d fields)\n", n);
                break;
            }
            float v[T_FIELDS];
            for(int k = 1; k < n; k++){
                v[k] = strtof(fields[k], nullptr);
            }
            uint32_t start = micros();
            planner.tick(DT, v[1], v[2], v[3], v[4]);
            uint32_t us = micros() - start;
            totalUs += us;
            if(us > worstUs){
                worstUs = us;
            }
            ticks++;
            if(us > runWorstUs){
                runWorstUs = us;
                runWorstTick = ticks;
                runWorstTilted = !planner.getPose().isLevel();
            }
            runSlow += us > 10000;

            int phases = 0;
            for(int i = 0; i < planner.getLegCount(); i++){
                if(planner.getPhase(i) == GaitPlanner::SWING){
                    phases |= 1 << i;
                }
            }
            float diff = 0;
            for(int i = 0; i < planner.getLegCount(); i++){
                for(int k = 0; k < 3; k++){
                    diff = fmaxf(diff, fabsf(planner.getFootInLegFrame(i)[k] - v[FEET_FIELD + i * 3 + k]));
                }
            }
            maxDiff = fmaxf(maxDiff, diff);
            if(phases != atoi(fields[SWING_FIELD])){
                phaseMismatches++;
                if(firstMismatch < 0){
                    firstMismatch = ticks;
                }
            }
            if(firstMismatch < 0){
                maxDiffBeforeMismatch = fmaxf(maxDiffBeforeMismatch, diff);
            }
            if(ticks % 500 == 0){
                Serial.printf("GAIT BENCH: %d ticks...\n", ticks);
            }
        }
        file.close();
        endRun();
        Serial.printf("GAIT BENCH: %d ticks in %d runs\n", ticks, resets);
        Serial.printf("GAIT BENCH: tick time mean %.0f us, worst %u us (budget 20000 us)\n",
                      ticks > 0 ? (double)totalUs / ticks : 0.0, (unsigned)worstUs);
        Serial.printf("GAIT BENCH: float vs Java: phase mismatches %d (first at tick %d), max foot difference "
                      "%.3f mm before it, %.3f mm overall\n", phaseMismatches, firstMismatch, maxDiffBeforeMismatch, maxDiff);
    }
}
