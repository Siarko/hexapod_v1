#include <unity.h>
#include <math.h>
#include "../../src/control/bodyLevel.h"

void setUp(void){}
void tearDown(void){}

static const float DEG = 3.14159265f / 180.0f;
static const float DT = 0.02f;

/**
 * The robot as the levelling sees it: the planner follows the command at 45 deg/s (and at most `reach`, its legs'
 * limit), the body follows the planner with the servos' lag (0.1 s), stands on a slope and sags under load; the IMU
 * measures the body relative to gravity two ticks late. `slow()`: the lag the robot showed in 00066 (the IMU's peaks
 * ~0.2 s after the command's) - the servos 0.15 s, the IMU 5 ticks
 */
struct Robot{
    float slopeRoll = 0, slopePitch = 0;
    float sagRoll = 0, sagPitch = 0;
    float reach = 1;   // rad: no limit
    float poseRoll = 0, posePitch = 0;
    float bodyRoll = 0, bodyPitch = 0;
    static const int MAX_DELAY = 8;
    float servoLag = 0.1f;
    int imuDelay = 2;
    float seenRoll[MAX_DELAY + 1] = {}, seenPitch[MAX_DELAY + 1] = {};
    Control::BodyLevel level;
    Control::BodyLevel::Input in;

    Robot(){
        in.on = true;
        in.standing = true;
        in.imuUsable = true;
    }

    Robot& slow(){
        servoLag = 0.15f;
        imuDelay = 5;
        return *this;
    }

    static float toward(float now, float target, float step){
        return now + fmaxf(-step, fminf(step, target - now));
    }

    /** One tick; the command given to the planner into roll / pitch */
    void tick(float& roll, float& pitch){
        in.measuredRoll = seenRoll[0];
        in.measuredPitch = seenPitch[0];
        in.poseRoll = poseRoll;
        in.posePitch = posePitch;
        level.update(in, roll, pitch);
        poseRoll = fmaxf(-reach, fminf(reach, toward(poseRoll, roll, 45 * DEG * DT)));
        posePitch = fmaxf(-reach, fminf(reach, toward(posePitch, pitch, 45 * DEG * DT)));
        float moveRoll = (poseRoll - bodyRoll) * DT / servoLag, movePitch = (posePitch - bodyPitch) * DT / servoLag;
        bodyRoll += moveRoll;
        bodyPitch += movePitch;
        for(int k = 0; k < imuDelay; k++){
            seenRoll[k] = seenRoll[k + 1];
            seenPitch[k] = seenPitch[k + 1];
        }
        seenRoll[imuDelay] = bodyRoll + slopeRoll + sagRoll;
        seenPitch[imuDelay] = bodyPitch + slopePitch + sagPitch;
    }

    float worldRoll() const { return bodyRoll + slopeRoll + sagRoll; }
    float worldPitch() const { return bodyPitch + slopePitch + sagPitch; }

    /** `seconds` of ticks; the largest |world - wanted| after `after` s (the overshoot, the rest) */
    float run(float seconds, float after = 0){
        float roll, pitch, worst = 0;
        for(int k = 0; k < seconds / DT; k++){
            tick(roll, pitch);
            if(k * DT >= after){
                worst = fmaxf(worst, fmaxf(fabsf(worldRoll() - in.wantRoll), fabsf(worldPitch() - in.wantPitch)));
            }
        }
        return worst;
    }
};

/** Off: the stick straight through, no correction; a slope stays a slope */
void test_off_passes_the_stick(){
    Robot r;
    r.in.on = false;
    r.slopeRoll = 10 * DEG;
    r.in.wantPitch = 5 * DEG;
    float roll, pitch;
    r.tick(roll, pitch);
    TEST_ASSERT_EQUAL_FLOAT(0, roll);
    TEST_ASSERT_EQUAL_FLOAT(5 * DEG, pitch);
    r.run(3);
    TEST_ASSERT_FLOAT_WITHIN(0.01f * DEG, 10, r.worldRoll() / DEG);
}

/** A flat floor: nothing to do - no drift, no rocking */
void test_flat_floor_stays(){
    Robot r;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0, r.run(10));
    TEST_ASSERT_EQUAL_FLOAT(0, r.level.correctionRoll);
}

/** Slopes in roll, pitch and both: level within 2 s, no overshoot past 1 deg, then within the dead band */
void test_slopes_are_levelled(){
    const float slopes[][2] = {{5, 0}, {10, 0}, {15, 0}, {0, 10}, {0, -15}, {7, 7}, {-10, 6}};
    for(const auto& s : slopes){
        Robot r;
        r.slopeRoll = s[0] * DEG;
        r.slopePitch = s[1] * DEG;
        float start = fmaxf(fabsf(s[0]), fabsf(s[1])) * DEG;
        float overshoot = 0;
        float roll, pitch;
        for(int k = 0; k < 2 / DT; k++){
            r.tick(roll, pitch);
            // past level the other way = an overshoot
            if(s[0] != 0 && r.worldRoll() * s[0] < 0) overshoot = fmaxf(overshoot, fabsf(r.worldRoll()));
            if(s[1] != 0 && r.worldPitch() * s[1] < 0) overshoot = fmaxf(overshoot, fabsf(r.worldPitch()));
        }
        TEST_ASSERT_TRUE_MESSAGE(overshoot < 1 * DEG, "overshoot");
        TEST_ASSERT_TRUE_MESSAGE(fabsf(r.worldRoll()) < 0.15f * start + 0.6f * DEG, "roll after 2 s");
        TEST_ASSERT_TRUE_MESSAGE(fabsf(r.worldPitch()) < 0.15f * start + 0.6f * DEG, "pitch after 2 s");
        TEST_ASSERT_TRUE_MESSAGE(r.run(5, 3) < 0.6f * DEG, "settled within the dead band");
        TEST_ASSERT_FALSE(r.level.limited);
    }
}

/** The legs' sag under load comes out the same way */
void test_sag_is_corrected(){
    Robot r;
    r.sagRoll = 2 * DEG;
    r.sagPitch = -1.5f * DEG;
    TEST_ASSERT_TRUE(r.run(6, 4) < 0.6f * DEG);
}

/** The stick with LEVEL on: the tilt relative to gravity, whatever the slope */
void test_stick_relative_to_gravity(){
    Robot r;
    r.slopeRoll = 10 * DEG;
    r.in.wantPitch = 8 * DEG;
    r.run(6);
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 0, r.worldRoll() / DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 8, r.worldPitch() / DEG);
}

/** A slope beyond the limit: levelled as far as it goes (20 deg), reported, the correction does not wind up */
void test_slope_beyond_range(){
    Robot r;
    r.slopeRoll = 25 * DEG;
    float roll, pitch;
    r.run(6);
    r.tick(roll, pitch);
    TEST_ASSERT_TRUE(r.level.limited);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -20, roll / DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 5, r.worldRoll() / DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -20, r.level.correctionRoll / DEG);
    // back on a level floor: no wound up correction to unwind first - a 20 deg change, the integrator's time constant
    // ~0.7 s (1 / RATE): within 1 deg in 3 s
    r.slopeRoll = 0;
    r.run(3);
    TEST_ASSERT_TRUE(fabsf(r.worldRoll()) < 1 * DEG);
}

/** The planner can't follow (its legs' reach, 8 deg here): the correction stops there instead of winding up */
void test_no_wind_up_where_the_planner_cannot_follow(){
    Robot r;
    r.reach = 8 * DEG;
    r.slopeRoll = 15 * DEG;
    r.run(10);
    TEST_ASSERT_TRUE(fabsf(r.level.correctionRoll) < 9.5f * DEG);
    TEST_ASSERT_TRUE(r.level.limited);   // reported: the slope beyond range at this height
}

/** No usable IMU reading: the correction held; lying down: reset */
void test_frozen_and_reset(){
    Robot r;
    r.slopeRoll = 10 * DEG;
    r.run(4);
    float held = r.level.correctionRoll;
    TEST_ASSERT_TRUE(held < -8 * DEG);
    r.in.imuUsable = false;
    r.slopeRoll = 0;   // even if the floor changed meanwhile: nothing to go by
    r.run(2);
    TEST_ASSERT_TRUE(r.level.frozen);
    TEST_ASSERT_EQUAL_FLOAT(held, r.level.correctionRoll);
    // standing up / lying down (not STANDING): held as well; lying: reset
    r.in.imuUsable = true;
    r.in.standing = false;
    r.run(1);
    TEST_ASSERT_EQUAL_FLOAT(held, r.level.correctionRoll);
    r.in.lying = true;
    float roll, pitch;
    r.tick(roll, pitch);
    TEST_ASSERT_EQUAL_FLOAT(0, r.level.correctionRoll);
    TEST_ASSERT_EQUAL_FLOAT(0, roll);
}

/**
 * Big and small slopes with the test's lag and the robot's (00066: a response check, removed, stopped big corrections
 * and took them back - the body jumped back and forth): levelled, the command moves one way - its steps back summed
 * (a slow swing too, not only a jump) under 0.5 deg
 */
void test_levels_with_the_robots_lag(){
    const float slopes[] = {1.2f, 3, 15, -18};
    for(int lag = 0; lag < 2; lag++){
        for(float s : slopes){
            Robot r;
            if(lag){
                r.slow();
            }
            r.slopeRoll = s * DEG;
            r.slopePitch = -s * 0.5f * DEG;
            float roll, pitch, lastRoll = 0, back = 0;
            for(int k = 0; k < 6 / DT; k++){
                r.tick(roll, pitch);
                // the command moves one way here (towards -slope): every step the other way counts
                back += fmaxf(0, (roll - lastRoll) * (s > 0 ? 1 : -1));
                lastRoll = roll;
            }
            TEST_ASSERT_TRUE_MESSAGE(back < 0.5f * DEG, "stepped back");
            TEST_ASSERT_TRUE(fabsf(r.worldRoll()) < 0.6f * DEG && fabsf(r.worldPitch()) < 0.6f * DEG);
        }
    }
}

/**
 * 00066: a board tilted by hand (-15 deg, held, +12, held, level) with the robot's lag - the body levels within a few
 * seconds of each hold, the command moves one way (its steps back summed under 1 deg per board move)
 */
void test_board_tilted_by_hand(){
    Robot r;
    r.slow();
    const float steps[][2] = {{-15, 3}, {12, 3}, {0, 3}};   // the board's pitch (deg) reached in 0.5 s, then held (s)
    float roll, pitch, lastPitch = 0;
    for(const auto& s : steps){
        float from = r.slopePitch, to = s[0] * DEG, back = 0;
        for(int k = 0; k < (0.5f + s[1]) / DT; k++){
            r.slopePitch = from + (to - from) * fminf(1.0f, k * DT / 0.5f);
            r.tick(roll, pitch);
            // the board's move needs the command the other way: every step back counts (a jump or a swing)
            back += fmaxf(0, (pitch - lastPitch) * (to > from ? 1 : -1));
            lastPitch = pitch;
        }
        TEST_ASSERT_TRUE_MESSAGE(back < 1 * DEG, "stepped back");
        TEST_ASSERT_TRUE_MESSAGE(fabsf(r.worldPitch()) < 1 * DEG, "levelled in the hold");
    }
}

/** The floor's slope for the planner's stability checks: the measured tilt less the planner's - levelled or not */
void test_slope_estimate(){
    Robot r;
    r.slopeRoll = 10 * DEG;
    r.slopePitch = -6 * DEG;
    r.run(5);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 10, r.level.slopeRoll / DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, -6, r.level.slopePitch / DEG);
    // the stick tilting the body on the same floor: still the floor's slope
    r.in.wantRoll = -8 * DEG;
    r.run(5);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 10, r.level.slopeRoll / DEG);
    // LEVEL off: none (the planner as before)
    r.in.on = false;
    r.run(0.1f);
    TEST_ASSERT_EQUAL_FLOAT(0, r.level.slopeRoll);
    TEST_ASSERT_EQUAL_FLOAT(0, r.level.slopePitch);
}

/** A leg in the air on four legs (hold): the rocking moves neither the correction nor the slope, HOLD_AFTER after too */
void test_hold_while_a_leg_swings(){
    Robot r;
    r.slopeRoll = 6 * DEG;
    r.run(5);
    float correction = r.level.correctionRoll, slope = r.level.slopeRoll;
    // the body tips 8 deg towards the lifted leg's corner (the robot, not the floor)
    r.in.hold = true;
    r.sagPitch = -8 * DEG;
    r.run(0.4f);
    TEST_ASSERT_EQUAL_FLOAT(correction, r.level.correctionRoll);
    TEST_ASSERT_EQUAL_FLOAT(0, r.level.correctionPitch);
    TEST_ASSERT_EQUAL_FLOAT(slope, r.level.slopeRoll);
    // it landed and rocked back - still held for HOLD_AFTER, then levelling again
    r.in.hold = false;
    r.sagPitch = 0;
    r.run(Control::BodyLevel::HOLD_AFTER - 0.05f);
    TEST_ASSERT_EQUAL_FLOAT(0, r.level.correctionPitch);
    r.sagPitch = 3 * DEG;   // a real sag now: corrected
    r.run(3);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, -3, r.level.correctionPitch / DEG);
}

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_off_passes_the_stick);
    RUN_TEST(test_flat_floor_stays);
    RUN_TEST(test_slopes_are_levelled);
    RUN_TEST(test_sag_is_corrected);
    RUN_TEST(test_stick_relative_to_gravity);
    RUN_TEST(test_slope_beyond_range);
    RUN_TEST(test_no_wind_up_where_the_planner_cannot_follow);
    RUN_TEST(test_frozen_and_reset);
    RUN_TEST(test_levels_with_the_robots_lag);
    RUN_TEST(test_board_tilted_by_hand);
    RUN_TEST(test_slope_estimate);
    RUN_TEST(test_hold_while_a_leg_swings);
    return UNITY_END();
}
