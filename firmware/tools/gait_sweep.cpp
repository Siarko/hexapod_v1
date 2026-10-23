// Stall sweep of the gait planner with the robot's calibration (hardware.h) - the table in docs/gait.md.
// Constant command for 10 s after 2 s warm-up: 16 directions x body heights x both turn directions;
// "stuck" = in some 1 s the body got less than 10 % of the commanded distance further. The second number:
// the mean distance per second / the commanded speed; the third: braking - the share of ticks the planner
// slowed the body down on its own (speed scale < 0.95: the stop-and-go a governor should avoid). ~30 s.
// (Until 2026-10-19 "stuck" was the planner's speed scale < 0.05 for 1 s - it missed a body pushed forward
// by the walk and back by the support shift every tick: scale 0.12, no progress.)
//
//   g++ -O2 -Isrc -o /tmp/gait_sweep tools/gait_sweep.cpp src/gait/gaitPlanner.cpp && /tmp/gait_sweep
//
// Options (environment): SIM=1 simulator servo limits, HMAX=110 highest height, HSTEP=10,
// JOINT_SPEED=deg/s joint speed limit (0 = none; default: the planner's), CENTER=mm stroke centring limit
// (0 = off; default: the planner's), GOVERNOR=k speed governor (stance >= k swings; 0 = off; default: the
// planner's), KNEE=deg lowest stance knee bend (0 = off; default: the planner's), LIST=1 every stuck case to stderr,
// TILT=deg body tilt held while walking (set standing first; TILT_AXIS=deg its direction: 0 = roll, the right
// side down, 90 = pitch, the front up) - the last line: the mean tilt reached while walking.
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
    float center = option("CENTER", -1);
    float knee = option("KNEE", -1);
    float governor = option("GOVERNOR", -1);
    float tiltDeg = option("TILT", 0), tiltAxis = option("TILT_AXIS", 0) * DEG;
    float tiltRoll = tiltDeg * DEG * cosf(tiltAxis), tiltPitch = tiltDeg * DEG * sinf(tiltAxis);
    double tiltSum = 0;
    long tiltTicks = 0;
    LegKinematics kinematics(RobotGeometry::COXA_LENGTH, RobotGeometry::FEMUR_LENGTH, RobotGeometry::TIBIA_LENGTH);
    JointLimits limits[6];
    for(int i = 0; i < 6; i++){
        limits[i] = sim ? simulatorLimits(RobotGeometry::LEGS[i])
                        : limitsFromCalibration(CALIBRATION[PLANNER_TO_FIRMWARE[i]], RobotGeometry::LEGS[i]);
    }
    printf("%s limits, heights 20..%.0f mm: stuck cases / all, mean speed / commanded\n", sim ? "simulator" : "robot", hmax);
    printf("speed     | yaw 0              | 0.15 rad/s         | 0.3 rad/s          | 0.6 rad/s\n");
    int total = 0;
    for(float speed : {40.f, 60.f, 80.f, 120.f, 160.f}){
        printf("%3.0f mm/s ", speed);
        for(float turn : {0.f, 0.15f, 0.3f, 0.6f}){
            int stuck = 0, cases = 0;
            double scaleSum = 0;
            long braking = 0, ticks = 0;
            for(float height = 20; height <= hmax + 1e-3f; height += hstep){
                for(int direction = 0; direction < 16; direction++){
                    for(float yawRate : {turn, -turn}){
                        float angle = direction * (float)M_PI / 8;
                        float vx = speed * cosf(angle), vy = speed * sinf(angle);
                        GaitPlanner planner(kinematics, RobotGeometry::LEGS, limits, 6);
                        if(jointSpeed >= 0){
                            planner.getConfig().maxJointSpeed = jointSpeed * DEG;
                        }
                        if(center >= 0){
                            planner.getConfig().maxCenteredStepOffset = center;
                        }
                        if(knee >= 0){
                            planner.getConfig().minStanceKnee = knee * DEG;
                        }
                        if(governor >= 0){
                            planner.setGovernorK(governor);
                        }
                        if(!planner.reset(height)){
                            continue;
                        }
                        if(tiltDeg != 0){
                            planner.setBodyTilt(tiltRoll, tiltPitch);
                            for(int t = 0; t < 50; t++){
                                planner.tick(0.02f, 0, 0, 0, 0);
                            }
                        }
                        for(int t = 0; t < 100; t++){
                            planner.tick(0.02f, vx, vy, 0, yawRate);
                        }
                        // body position over the last second (WINDOW + 1 ticks)
                        const int WINDOW = 50;
                        float px[WINDOW + 1], py[WINDOW + 1];
                        bool stalled = false;
                        double progress = 0;
                        int windows = 0;
                        for(int t = 0; t < 500; t++){
                            planner.tick(0.02f, vx, vy, 0, yawRate);
                            braking += planner.getSpeedScale() < 0.95f;
                            ticks++;
                            tiltSum += hypotf(planner.getPose().roll, planner.getPose().pitch) / DEG;
                            tiltTicks++;
                            px[t % (WINDOW + 1)] = planner.getPose().x;
                            py[t % (WINDOW + 1)] = planner.getPose().y;
                            if(t >= WINDOW){
                                int then = (t - WINDOW) % (WINDOW + 1);
                                float moved = hypotf(planner.getPose().x - px[then], planner.getPose().y - py[then]);
                                stalled |= moved < 0.1f * speed;
                                progress += moved / speed;
                                windows++;
                            }
                        }
                        cases++;
                        scaleSum += progress / windows;
                        if(stalled){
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
            printf("| %3d/%d %.2f %2.0f%% ", stuck, cases, scaleSum / cases, 100.0 * braking / ticks);
        }
        printf("\n");
    }
    printf("total stuck: %d\n", total);
    if(tiltDeg != 0){
        printf("tilt %.0f deg (axis %.0f): mean reached %.1f deg\n", tiltDeg, tiltAxis / DEG, tiltSum / tiltTicks);
    }
    return 0;
}
