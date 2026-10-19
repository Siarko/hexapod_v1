// Stall sweep of the gait planner with the robot's calibration (hardware.h) - the table in docs/gait.md.
// Constant command for 10 s after 2 s warm-up: 16 directions x body heights x both turn directions;
// "stuck" = body blocked (speed scale < 0.05) for over 1 s. Takes ~30 s.
//
//   g++ -O2 -Isrc -o /tmp/gait_sweep tools/gait_sweep.cpp src/gait/gaitPlanner.cpp && /tmp/gait_sweep
//
// Options (environment): SIM=1 simulator servo limits, HMAX=110 highest height, HSTEP=10,
// JOINT_SPEED=deg/s joint speed limit (0 = none; default: the planner's), LIST=1 every stuck case to stderr.
#include <initializer_list>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "gait/servoLimits.h"
#include "gait/gaitPlanner.h"
#include "hardware/hardware.h"

using namespace Gait;

static const float DEG = (float)(M_PI / 180);
// firmware leg 1..6 (clockwise from the right front)
static const LegMath::Calibration CALIBRATION[6] = {
    {OFFSET_COXA_1 * DEG, OFFSET_FEMUR_1 * DEG, OFFSET_TIBIA_1 * DEG, INVERT_COXA_1, INVERT_FEMUR_1, INVERT_TIBIA_1},
    {OFFSET_COXA_2 * DEG, OFFSET_FEMUR_2 * DEG, OFFSET_TIBIA_2 * DEG, INVERT_COXA_2, INVERT_FEMUR_2, INVERT_TIBIA_2},
    {OFFSET_COXA_3 * DEG, OFFSET_FEMUR_3 * DEG, OFFSET_TIBIA_3 * DEG, INVERT_COXA_3, INVERT_FEMUR_3, INVERT_TIBIA_3},
    {OFFSET_COXA_4 * DEG, OFFSET_FEMUR_4 * DEG, OFFSET_TIBIA_4 * DEG, INVERT_COXA_4, INVERT_FEMUR_4, INVERT_TIBIA_4},
    {OFFSET_COXA_5 * DEG, OFFSET_FEMUR_5 * DEG, OFFSET_TIBIA_5 * DEG, INVERT_COXA_5, INVERT_FEMUR_5, INVERT_TIBIA_5},
    {OFFSET_COXA_6 * DEG, OFFSET_FEMUR_6 * DEG, OFFSET_TIBIA_6 * DEG, INVERT_COXA_6, INVERT_FEMUR_6, INVERT_TIBIA_6},
};
// planner leg (LF, LM, LB, RB, RM, RF) -> firmware leg index
static const int PLANNER_TO_FIRMWARE[6] = {5, 4, 3, 2, 1, 0};

static float option(const char* name, float fallback){
    const char* value = getenv(name);
    return value ? (float)atof(value) : fallback;
}

int main(){
    bool sim = getenv("SIM") != nullptr;
    bool list = getenv("LIST") != nullptr;
    float hmax = option("HMAX", 110), hstep = option("HSTEP", 10);
    float jointSpeed = option("JOINT_SPEED", -1);
    LegKinematics kinematics(RobotGeometry::COXA_LENGTH, RobotGeometry::FEMUR_LENGTH, RobotGeometry::TIBIA_LENGTH);
    JointLimits limits[6];
    for(int i = 0; i < 6; i++){
        limits[i] = sim ? simulatorLimits(RobotGeometry::LEGS[i])
                        : limitsFromCalibration(CALIBRATION[PLANNER_TO_FIRMWARE[i]], RobotGeometry::LEGS[i]);
    }
    printf("%s limits, heights 20..%.0f mm: stuck cases / all, mean speed scale\n", sim ? "simulator" : "robot", hmax);
    printf("speed     | yaw 0          | 0.15 rad/s     | 0.3 rad/s      | 0.6 rad/s\n");
    int total = 0;
    for(float speed : {40.f, 60.f, 80.f, 120.f, 160.f}){
        printf("%3.0f mm/s ", speed);
        for(float turn : {0.f, 0.15f, 0.3f, 0.6f}){
            int stuck = 0, cases = 0;
            double scaleSum = 0;
            for(float height = 20; height <= hmax + 1e-3f; height += hstep){
                for(int direction = 0; direction < 16; direction++){
                    for(float yawRate : {turn, -turn}){
                        float angle = direction * (float)M_PI / 8;
                        float vx = speed * cosf(angle), vy = speed * sinf(angle);
                        GaitPlanner planner(kinematics, RobotGeometry::LEGS, limits, 6);
                        if(jointSpeed >= 0){
                            planner.setMaxJointSpeed(jointSpeed * DEG);
                        }
                        if(!planner.reset(height)){
                            continue;
                        }
                        for(int t = 0; t < 100; t++){
                            planner.tick(0.02f, vx, vy, 0, yawRate);
                        }
                        int blocked = 0, longest = 0;
                        double sum = 0;
                        for(int t = 0; t < 500; t++){
                            planner.tick(0.02f, vx, vy, 0, yawRate);
                            sum += planner.getSpeedScale();
                            blocked = planner.getSpeedScale() < 0.05f ? blocked + 1 : 0;
                            longest = blocked > longest ? blocked : longest;
                        }
                        cases++;
                        scaleSum += sum / 500;
                        if(longest > 50){
                            stuck++;
                            if(list){
                                fprintf(stderr, "stuck: %.0f mm/s direction %d (x%.1f y%.1f) yaw %+.2f height %.0f\n",
                                        speed, direction, vx, vy, yawRate, height);
                            }
                        }
                    }
                }
            }
            total += stuck;
            printf("| %3d/%d %.2f ", stuck, cases, scaleSum / cases);
        }
        printf("\n");
    }
    printf("total stuck: %d\n", total);
    return 0;
}
