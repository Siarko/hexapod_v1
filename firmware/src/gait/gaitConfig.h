#ifndef GAIT_CONFIG_H2S_H
#define GAIT_CONFIG_H2S_H

#include "robotGeometry.h"

namespace Gait {

    /**
     * The gait planner's tuning (GaitPlanner::getConfig()): the defaults are the robot's - port of
     * pl.siarko.robot.gait.GaitConfig (keep both in sync; the reasoning behind each value is there). The planner reads
     * the values every tick - change them between ticks; governorK through GaitPlanner::setGovernorK (it drops the
     * cached limit).
     */
    struct GaitConfig{
        float swingDuration = 0.3f;
        float stepHeight = 15.0f;
        float minStabilityMargin = 10.0f;
        float liftAheadTime = 0.8f;
        float footholdFraction = 0.8f;
        float maxStepOffset = 35.0f;
        /** Stroke centring: a foothold as far ahead as the foot was behind at lift-off, at most this, mm (0 = off) */
        float maxCenteredStepOffset = 55.0f;
        /**
         * Speed governor: a stance lasts at least this many swings (0 = off) - see Governor. Sweep (20-120 mm):
         * 2.0 = no stuck case, braking at 160 mm/s 19 % -> 4 %; 1.6: 1 stuck; 1.0-1.3: 20-32
         */
        float governorK = 2.0f;
        /** Largest body tilt (roll and pitch together), rad */
        float maxTilt = (float)(20 * M_PI / 180);
        /** A stance knee stays bent at least this much, rad (the body waits; "not further"), 0 = off */
        float minStanceKnee = (float)(8 * M_PI / 180);
        float comfortRadius = 60.0f;
        float legClearance = 25.0f;
        /** Feet stay this far from the coxa axis (high up the servos could put them under it), mm */
        float minFootRadius = RobotGeometry::COXA_LENGTH + 20;
        /** Highest body height when walking, mm - above it there is almost no reach left for stepping */
        float maxBodyHeight = 120.0f;
        /**
         * Fastest a joint may turn, rad/s (0 = no limit) - 300 deg/s, the servos do 460 without load. Swings
         * take as long as their joint moves need (at least swingDuration), the body slows down for its stance
         * legs. Off by default (stalls on the robot at 300 deg/s) - see GaitConfig.java.
         */
        float maxJointSpeed = 0;
        /** Idle this long -> feet step back to their neutral points, s */
        float settleDelay = 1.0f;
        /** Closer than this a settling step would be a barely visible shuffle, mm */
        float settleTolerance = 6.0f;
        /** Same while the body goes up or down (the neutral points move with the height) */
        float movingSettleTolerance = 8.0f;
        float settleSwingDuration = 0.5f;
        float settleStepHeight = 10.0f;
        /** Acceleration limits: mm/s^2, rad/s^2, mm/s^2 (height) */
        float maxAcceleration = 200.0f;
        float maxYawAcceleration = 2.0f;
        float maxHeightAcceleration = 40.0f;
        /**
         * Lying down / standing up (and the four legs transitions): body height speed (mm/s), its acceleration
         * (mm/s^2), the steps' duration (s) - 3.7 s from the floor to 50 mm (see GaitConfig.java)
         */
        float postureHeightSpeed = 40.0f;
        float postureHeightAcceleration = 150.0f;
        float postureSwingDuration = 0.3f;
        float restHeight = 20.0f;
        /** At rest the feet are this far above the floor, mm */
        float restFootLift = 2.0f;
        /** minStabilityMargin on four legs, mm (5 until 2026-10-26: the robot tipped at every step) - see GaitConfig.java */
        float quadStabilityMargin = 10.0f;
        /** One leg's share of the robot's mass: the raised legs' centre of mass on four legs (0 = the body origin) - see GaitConfig.java */
        float legMassShare = 0.0f;
        /**
         * Quadruped mode: the neutral points of the four legs left turn towards the front - the middle ones by
         * quadMiddleTurn, the rear ones by quadRearTurn - then move together so that their centre is under the
         * centre of mass, rad
         */
        float quadMiddleTurn = (float)(30 * (M_PI / 180));
        float quadRearTurn = (float)(40 * (M_PI / 180));
        /** The raised legs' pose: coxa turned towards the front from its centre, femur up from level, knee bend, rad */
        float raisedCoxaTurn = (float)(20 * (M_PI / 180));
        float raisedFemur = (float)(45 * (M_PI / 180));
        float raisedTibia = (float)(40 * (M_PI / 180));
        /** Quadruped mode: the body shifts at least this fast (Crawl, the way into / out of it: shiftBody), mm/s */
        float quadShiftSpeed = 40.0f;
        /**
         * The four legs crawl (Crawl): each step the body shifts for quadShiftTime (all four feet down) and a leg
         * swings for swingDuration; every foot stays within quadStride of its neutral point - see GaitConfig.java
         */
        float quadShiftTime = 0.3f;
        /** The crawl holds the body still this long after a shift before the leg lifts (the servos' lag), s - see GaitConfig.java */
        float quadLiftDelay = 0.15f;
        float quadStride = 25.0f;
        /** The crawl shifts the body this much further into the triangle than the stability margin needs, mm */
        float quadSwayExtra = 0.0f;
        /** Body height range on four legs, mm (the way in moves the body into it) - see GaitConfig.java */
        float quadMinHeight = 40.0f, quadMaxHeight = 75.0f;
        /** The body tilt (roll and pitch together) on four legs while walking, rad - see GaitConfig.java */
        float quadWalkTilt = (float)(5 * (M_PI / 180));
        /** How long raising or lowering a leg takes, s */
        float raiseDuration = 1.2f;
        /** Dance: how fast a raised leg's joints follow setRaisedOffset (rad/s) and the body setHeightBob (mm/s) */
        float raisedOffsetSpeed = 4.0f;
        float heightBobSpeed = 100.0f;
        /** Raising a leg first lifts the foot straight up this much (lowering: puts it down from there), mm */
        float raiseLift = 20.0f;
    };
}

#endif
