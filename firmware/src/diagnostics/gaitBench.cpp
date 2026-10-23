#include "gaitBench.h"
#include <Arduino.h>
#include <SD.h>
#include "../gait/gaitPlanner.h"

namespace GaitBench {

    static const char* TRACE = "/gait/trace.csv";
    static const float DT = 0.02f;

    using namespace Gait;

    static LegKinematics kinematics(RobotGeometry::COXA_LENGTH, RobotGeometry::FEMUR_LENGTH, RobotGeometry::TIBIA_LENGTH);
    static JointLimits limits[RobotGeometry::LEG_COUNT];
    static GaitPlanner planner(kinematics, RobotGeometry::LEGS, limits, RobotGeometry::LEG_COUNT);

    void run(){
        for(int i = 0; i < RobotGeometry::LEG_COUNT; i++){
            limits[i] = simulatorLimits(RobotGeometry::LEGS[i]);
        }
        File file = SD.open(TRACE);
        if(!file){
            Serial.printf("GAIT BENCH: %s not found - upload it: tools/sd.py put test/test_gait/trace.csv %s\n", TRACE, TRACE);
            return;
        }
        Serial.print("GAIT BENCH: replaying the Java trace...\n");
        char line[1024];
        char* fields[40];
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
            for(char* token = strtok(line, ",\r"); token != nullptr && n < 40; token = strtok(nullptr, ",\r")){
                fields[n++] = token;
            }
            if(fields[0][0] == 'R' || fields[0][0] == 'Z'){
                endRun();
                if(fields[0][0] == 'R'){
                    planner.reset(strtof(fields[1], nullptr));
                }else{
                    planner.resetResting();
                }
                resets++;
                continue;
            }
            if(fields[0][0] == 'U'){
                planner.standUp(strtof(fields[1], nullptr));
                continue;
            }
            if(fields[0][0] == 'D'){
                planner.lieDown();
                continue;
            }
            if(fields[0][0] == 'B'){
                planner.setBodyTilt(strtof(fields[1], nullptr), strtof(fields[2], nullptr));
                continue;
            }
            if(n != 30){
                Serial.printf("GAIT BENCH: malformed line (%d fields)\n", n);
                break;
            }
            float v[30];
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
                    diff = fmaxf(diff, fabsf(planner.getFootInLegFrame(i)[k] - v[12 + i * 3 + k]));
                }
            }
            maxDiff = fmaxf(maxDiff, diff);
            if(phases != atoi(fields[11])){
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
