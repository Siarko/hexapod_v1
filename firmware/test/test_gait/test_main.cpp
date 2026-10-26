#include <unity.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "../../src/gait/gaitPlanner.h"
#include "../../src/gait/dance.h"

/*
 * Replays trace.csv, recorded from the Java GaitPlanner (sim: GaitTraceExport), and expects the same output every
 * tick, bit for bit. Run from the firmware directory (pio test does).
 * Rows (format: GaitTraceExport.java): R,height reset / Z resetResting (a new planner) / r,height / z (the same
 * planner, as GaitDriver) / U,height standUp / D lieDown / B,roll,pitch setBodyTilt / G,roll,pitch setFloorSlope /
 * Q,0|1 setQuadruped /
 * C,name,value a tuning setter / H,value maxStepHeight() / N,bpm Dance.tick / S Dance.stop /
 * T,vx,vy,vz,yaw, x,y,z,yaw,roll,pitch, speedScale,stabilityMargin,governorScale, swing,raised,
 * 6x foot in the leg frame, 6x neutral point - a tick and its expected output.
 */

using namespace Gait;

static const char* TRACE = "test/test_gait/trace.csv";
static const float DT = 0.02f;
static const int T_FIELDS = 1 + 4 + 6 + 3 + 2 + 18 + 18;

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

/** The same float: the same bits (-0 is not 0), any NaN equals a NaN */
static bool same(float a, float b){
    if(isnan(a) || isnan(b)){
        return isnan(a) && isnan(b);
    }
    uint32_t x, y;
    memcpy(&x, &a, 4);
    memcpy(&y, &b, 4);
    return x == y;
}

static char where[256];

/** Fails with the column's name and both values (also in hex float - the last bits) */
static void expectSame(float expected, float actual, const char* column, int index){
    if(!same(expected, actual)){
        char message[400];
        snprintf(message, sizeof(message), "%s, %s%s%d: expected %.9g (%a), got %.9g (%a)", where, column,
                 index >= 0 ? " " : "", index, expected, expected, actual, actual);
        TEST_FAIL_MESSAGE(message);
    }
}

static void tune(GaitPlanner& planner, const char* name, float value){
    if(strcmp(name, "maxJointSpeed") == 0) planner.getConfig().maxJointSpeed = value;
    else if(strcmp(name, "governorK") == 0) planner.setGovernorK(value);
    else if(strcmp(name, "minStanceKnee") == 0) planner.getConfig().minStanceKnee = value;
    else if(strcmp(name, "maxCenteredStepOffset") == 0) planner.getConfig().maxCenteredStepOffset = value;
    else if(strcmp(name, "stepHeight") == 0) planner.getConfig().stepHeight = value;
    else if(strcmp(name, "restHeight") == 0) planner.getConfig().restHeight = value;
    else TEST_FAIL_MESSAGE("unknown tuning name in trace.csv");
}

void test_planner_matches_the_java_traces(void){
    FILE* file = fopen(TRACE, "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(file, "trace.csv not found - run the tests from firmware/");

    GaitPlanner* planner = nullptr;
    Dance dance;
    static char line[4096];
    char* f[64];
    int ticks = 0, line_no = 0, checks = 0;
    while(fgets(line, sizeof(line), file) != nullptr){
        line_no++;
        if(line[0] == '#'){
            continue;
        }
        int n = split(line, f, 64);
        snprintf(where, sizeof(where), "trace line %d (tick %d)", line_no, ticks + 1);
        char kind = f[0][0];
        if(kind == 'R' || kind == 'Z'){
            delete planner;
            planner = new GaitPlanner(kinematics, RobotGeometry::LEGS, limits, RobotGeometry::LEG_COUNT);
            dance = Dance();
            TEST_ASSERT_TRUE(kind == 'R' ? planner->reset(strtof(f[1], nullptr)) : planner->resetResting());
            continue;
        }
        if(kind == 'L'){
            // the servo travel of a leg, read live by the planners (Java: JointLimits)
            JointLimits& l = limits[atoi(f[1])];
            for(int j = 0; j < 3; j++){
                l.center[j] = strtof(f[2 + j], nullptr);
                l.half[j] = strtof(f[5 + j], nullptr);
            }
            continue;
        }
        TEST_ASSERT_NOT_NULL(planner);
        switch(kind){
            case 'r':
                TEST_ASSERT_TRUE(planner->reset(strtof(f[1], nullptr)));
                continue;
            case 'z':
                TEST_ASSERT_TRUE(planner->resetResting());
                dance.restart();
                continue;
            case 'U':
                planner->standUp(strtof(f[1], nullptr));
                continue;
            case 'D':
                planner->lieDown();
                continue;
            case 'B':
                planner->setBodyTilt(strtof(f[1], nullptr), strtof(f[2], nullptr));
                continue;
            case 'G':
                planner->setFloorSlope(strtof(f[1], nullptr), strtof(f[2], nullptr));
                continue;
            case 'Q':
                planner->setQuadruped(atoi(f[1]) != 0);
                continue;
            case 'C':
                tune(*planner, f[1], strtof(f[2], nullptr));
                continue;
            case 'H':
                expectSame(strtof(f[1], nullptr), planner->maxStepHeight(), "maxStepHeight", -1);
                checks++;
                continue;
            case 'N':
                dance.tick(*planner, RobotGeometry::LEGS, DT, strtof(f[1], nullptr),
                           planner->getPose().roll / planner->getConfig().maxTilt);
                continue;
            case 'S':
                Dance::stop(*planner);
                dance.restart();
                continue;
            default:
                break;
        }
        TEST_ASSERT_EQUAL_MESSAGE('T', kind, "unknown trace row");
        TEST_ASSERT_EQUAL_MESSAGE(T_FIELDS, n, "malformed trace line");
        float v[T_FIELDS];
        for(int k = 1; k < n; k++){
            v[k] = strtof(f[k], nullptr);   // (the masks too, unused)
        }
        planner->tick(DT, v[1], v[2], v[3], v[4]);
        ticks++;

        int swing = 0, raised = 0;
        for(int i = 0; i < planner->getLegCount(); i++){
            if(planner->getPhase(i) == GaitPlanner::SWING){
                swing |= 1 << i;
            }else if(planner->getPhase(i) == GaitPlanner::RAISED){
                raised |= 1 << i;
            }
        }
        TEST_ASSERT_EQUAL_INT_MESSAGE(atoi(f[14]), swing, where);
        TEST_ASSERT_EQUAL_INT_MESSAGE(atoi(f[15]), raised, where);
        const BodyPose& pose = planner->getPose();
        const float actual[9] = {pose.x, pose.y, pose.z, pose.yaw, pose.roll, pose.pitch,
                                 planner->getSpeedScale(), planner->getStabilityMargin(), planner->getGovernorScale()};
        static const char* const NAMES[9] = {"x", "y", "z", "yaw", "roll", "pitch", "speedScale", "stabilityMargin",
                                             "governorScale"};
        for(int k = 0; k < 9; k++){
            expectSame(v[5 + k], actual[k], NAMES[k], -1);
        }
        for(int i = 0; i < planner->getLegCount(); i++){
            const float* foot = planner->getFootInLegFrame(i);
            const float* neutral = planner->getNeutralPoint(i);
            for(int k = 0; k < 3; k++){
                expectSame(v[16 + i * 3 + k], foot[k], k == 0 ? "foot x, leg" : k == 1 ? "foot y, leg" : "foot z, leg", i);
                expectSame(v[34 + i * 3 + k], neutral[k], k == 0 ? "neutral x, leg" : k == 1 ? "neutral y, leg" : "neutral z, leg", i);
            }
        }
    }
    fclose(file);
    delete planner;
    printf("replayed %d ticks and %d maxStepHeight checks, every value bit-identical\n", ticks, checks);
    TEST_ASSERT_GREATER_THAN(12000, ticks);
}

/** A reset to an impossible height fails and leaves the planner as it was (B20) - here on four legs */
void test_failed_reset_changes_nothing(void){
    for(int i = 0; i < RobotGeometry::LEG_COUNT; i++){
        limits[i] = simulatorLimits(RobotGeometry::LEGS[i]);
    }
    GaitPlanner* planner = new GaitPlanner(kinematics, RobotGeometry::LEGS, limits, RobotGeometry::LEG_COUNT);
    TEST_ASSERT_TRUE(planner->reset(60));
    planner->setQuadruped(true);
    for(int t = 0; t < 1500 && !planner->isQuadruped(); t++){
        planner->tick(DT, 0, 0, 0, 0);
    }
    TEST_ASSERT_TRUE_MESSAGE(planner->isQuadruped(), "not on four legs after 30 s");
    float z = planner->getPose().z;
    float neutral0 = planner->getNeutralPoint(0)[0];
    TEST_ASSERT_FALSE(planner->reset(1000));
    TEST_ASSERT_TRUE(planner->isQuadruped());
    TEST_ASSERT_TRUE(planner->isQuadrupedWanted());
    TEST_ASSERT_EQUAL_FLOAT(z, planner->getPose().z);
    TEST_ASSERT_EQUAL_FLOAT(neutral0, planner->getNeutralPoint(0)[0]);
    int raised = 0;
    for(int i = 0; i < RobotGeometry::LEG_COUNT; i++){
        raised += planner->getPhase(i) == GaitPlanner::RAISED;
    }
    TEST_ASSERT_EQUAL_INT(2, raised);
    // and it still walks on four (3 s: the crawl waits for the body before each lift since 2026-10-26)
    for(int t = 0; t < 150; t++){
        planner->tick(DT, 0, 40, 0, 0);
    }
    TEST_ASSERT_TRUE(planner->isQuadruped());
    TEST_ASSERT_TRUE(planner->getPose().y > 20);
    delete planner;
}

/** standUp outside restHeight..maxBodyHeight still ends, NaN is ignored (B18; Java standUpOutsideTheRangeStillEnds) */
void test_stand_up_outside_the_range_still_ends(void){
    for(int i = 0; i < RobotGeometry::LEG_COUNT; i++){
        limits[i] = simulatorLimits(RobotGeometry::LEGS[i]);
    }
    const float targets[] = {0, 500};
    for(float target : targets){
        GaitPlanner* planner = new GaitPlanner(kinematics, RobotGeometry::LEGS, limits, RobotGeometry::LEG_COUNT);
        TEST_ASSERT_TRUE(planner->resetResting());
        planner->standUp(NAN);
        for(int t = 0; t < 50; t++){
            planner->tick(DT, 0, 0, 0, 0);
        }
        TEST_ASSERT_EQUAL_INT(GaitPlanner::RESTING, planner->getPosture());
        planner->standUp(target);
        for(int t = 0; t < 2000 && planner->getPosture() != GaitPlanner::STANDING; t++){
            planner->tick(DT, 0, 0, 0, 0);
        }
        TEST_ASSERT_EQUAL_INT(GaitPlanner::STANDING, planner->getPosture());
        float expected = target == 0 ? planner->getConfig().restHeight : planner->getConfig().maxBodyHeight;
        TEST_ASSERT_FLOAT_WITHIN(0.1f, expected, planner->getPose().z);
        delete planner;
    }
}

/** minf / maxf as Java's Math.min / max: NaN wins, -0 below +0 (a different zero can change an atan2 later) */
void test_min_max_as_java(void){
    TEST_ASSERT_TRUE(signbit(GaitMath::minf(0.0f, -0.0f)));
    TEST_ASSERT_TRUE(signbit(GaitMath::minf(-0.0f, 0.0f)));
    TEST_ASSERT_FALSE(signbit(GaitMath::maxf(0.0f, -0.0f)));
    TEST_ASSERT_FALSE(signbit(GaitMath::maxf(-0.0f, 0.0f)));
    TEST_ASSERT_TRUE(isnan(GaitMath::minf(NAN, 1)));
    TEST_ASSERT_TRUE(isnan(GaitMath::minf(1, NAN)));
    TEST_ASSERT_TRUE(isnan(GaitMath::maxf(NAN, 1)));
    TEST_ASSERT_TRUE(isnan(GaitMath::maxf(1, NAN)));
    TEST_ASSERT_EQUAL_FLOAT(1, GaitMath::minf(1, 2));
    TEST_ASSERT_EQUAL_FLOAT(2, GaitMath::maxf(1, 2));
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_planner_matches_the_java_traces);
    RUN_TEST(test_failed_reset_changes_nothing);
    RUN_TEST(test_stand_up_outside_the_range_still_ends);
    RUN_TEST(test_min_max_as_java);
    return UNITY_END();
}
