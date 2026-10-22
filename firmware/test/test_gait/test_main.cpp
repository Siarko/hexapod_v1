#include <unity.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "../../src/gait/gaitPlanner.h"
#include "../../src/gait/dance.h"

/*
 * Replays trace.csv, recorded from the Java GaitPlanner (sim: GaitTraceExport), and expects the same
 * output every tick. Run from the firmware directory (pio test does).
 * Rows (format: GaitTraceExport.java): R,height reset / Z resetResting / U,height standUp / D lieDown /
 * B,roll,pitch setBodyTilt / Q,0|1 setQuadruped / T,vx,vy,vz,yaw, x,y,z,yaw, speedScale,stabilityMargin,
 * swing,raised (bit i = leg i in SWING / RAISED), 6x foot in the leg frame - a tick and its expected output.
 */

using namespace Gait;

static const char* TRACE = "test/test_gait/trace.csv";
static const float DT = 0.02f;
/** Same float operations, double math functions - only libm vs Java last-bit differences remain */
static const float TOLERANCE_MM = 1e-3f;

static LegKinematics kinematics(RobotGeometry::COXA_LENGTH, RobotGeometry::FEMUR_LENGTH, RobotGeometry::TIBIA_LENGTH);
static JointLimits limits[RobotGeometry::LEG_COUNT];

void setUp(void){
    for(int i = 0; i < RobotGeometry::LEG_COUNT; i++){
        limits[i] = simulatorLimits(RobotGeometry::LEGS[i]);
    }
}
void tearDown(void){}

/** Splits a CSV line in place, returns the field count */
static int split(char* line, char** fields, int max){
    int n = 0;
    for(char* token = strtok(line, ",\n"); token != nullptr && n < max; token = strtok(nullptr, ",\n")){
        fields[n++] = token;
    }
    return n;
}

void test_planner_matches_the_java_traces(void){
    FILE* file = fopen(TRACE, "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(file, "trace.csv not found - run the tests from firmware/");

    GaitPlanner* planner = nullptr;
    Dance dance;
    static char line[2048];
    char* f[64];
    int ticks = 0, line_no = 0;
    float maxError = 0;
    while(fgets(line, sizeof(line), file) != nullptr){
        line_no++;
        if(line[0] == '#'){
            continue;
        }
        int n = split(line, f, 64);
        if(f[0][0] == 'R' || f[0][0] == 'Z'){
            delete planner;
            planner = new GaitPlanner(kinematics, RobotGeometry::LEGS, limits, RobotGeometry::LEG_COUNT);
            dance = Dance();
            TEST_ASSERT_TRUE(f[0][0] == 'R' ? planner->reset(strtof(f[1], nullptr)) : planner->resetResting());
            continue;
        }
        if(f[0][0] == 'U'){
            planner->standUp(strtof(f[1], nullptr));
            continue;
        }
        if(f[0][0] == 'D'){
            planner->lieDown();
            continue;
        }
        if(f[0][0] == 'B'){
            planner->setBodyTilt(strtof(f[1], nullptr), strtof(f[2], nullptr));
            continue;
        }
        if(f[0][0] == 'Q'){
            planner->setQuadruped(atoi(f[1]) != 0);
            continue;
        }
        if(f[0][0] == 'N'){
            dance.tick(*planner, RobotGeometry::LEGS, DT, strtof(f[1], nullptr),
                       planner->getPose().roll / planner->getMaxTilt());
            continue;
        }
        if(f[0][0] == 'S'){
            Dance::stop(*planner);
            dance.restart();
            continue;
        }
        TEST_ASSERT_EQUAL_MESSAGE(1 + 4 + 4 + 2 + 2 + 18, n, "malformed trace line");
        TEST_ASSERT_NOT_NULL(planner);
        float v[32];
        for(int k = 1; k < n; k++){
            v[k] = strtof(f[k], nullptr);   // (the masks too, unused)
        }
        planner->tick(DT, v[1], v[2], v[3], v[4]);
        ticks++;

        char where[96];
        snprintf(where, sizeof(where), "trace line %d (tick %d)", line_no, ticks);
        int swing = 0, raised = 0;
        for(int i = 0; i < planner->getLegCount(); i++){
            if(planner->getPhase(i) == GaitPlanner::SWING){
                swing |= 1 << i;
            }else if(planner->getPhase(i) == GaitPlanner::RAISED){
                raised |= 1 << i;
            }
        }
        TEST_ASSERT_EQUAL_INT_MESSAGE(atoi(f[11]), swing, where);
        TEST_ASSERT_EQUAL_INT_MESSAGE(atoi(f[12]), raised, where);
        const BodyPose& pose = planner->getPose();
        const float expectedPose[4] = {v[5], v[6], v[7], v[8]};
        const float actualPose[4] = {pose.x, pose.y, pose.z, pose.yaw};
        for(int k = 0; k < 4; k++){
            maxError = fmaxf(maxError, fabsf(actualPose[k] - expectedPose[k]));
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOLERANCE_MM, expectedPose[k], actualPose[k], where);
        }
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1e-3f, v[9], planner->getSpeedScale(), where);
        for(int i = 0; i < planner->getLegCount(); i++){
            const float* foot = planner->getFootInLegFrame(i);
            for(int k = 0; k < 3; k++){
                float expected = v[13 + i * 3 + k];
                maxError = fmaxf(maxError, fabsf(foot[k] - expected));
                TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOLERANCE_MM, expected, foot[k], where);
            }
        }
    }
    fclose(file);
    delete planner;
    printf("replayed %d ticks, max difference %g mm\n", ticks, maxError);
    TEST_ASSERT_GREATER_THAN(2000, ticks);
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_planner_matches_the_java_traces);
    return UNITY_END();
}
