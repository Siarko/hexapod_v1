package pl.siarko.robot.gait;

import pl.siarko.robot.RobotGeometry;

/**
 * The gait planner's tuning (GaitPlanner.getConfig()): the defaults are the robot's. The planner reads the values
 * every tick - change them between ticks; governorK through GaitPlanner.setGovernorK (it drops the cached limit).
 * C++: gait/gaitConfig.h (keep both in sync).
 */
public class GaitConfig {

    /** How long a leg is in the air, s */
    public float swingDuration = 0.3f;
    /** How high the foot is lifted, mm */
    public float stepHeight = 15f;
    /** Required distance of the centre of mass from the support polygon edge, mm */
    public float minStabilityMargin = 10f;
    /**
     * minStabilityMargin on four legs, mm. 5 until 2026-10-26: the robot tipped 5-8 deg towards the lifted leg's corner
     * at every step (00072 - the servos' slack, the legs' sag). The harness (quadsweep grid 40-75 mm, with
     * quadLiftDelay): 10 - no pause over 3.7 s, 18 of 1368 cases leave a foot off its point idle; 12 - 50
     */
    public float quadStabilityMargin = 10f;
    /**
     * One leg's share of the whole robot's mass (the legs are equal - only the ratio matters): on four legs the raised
     * legs move the centre of mass forward (GaitPlanner.updateComOffset) and the stance is centred under it
     * (NeutralPoints.centreQuadruped). The weights say ~0.11 (18 servos are most of the 0.715 kg) = 28 mm forward, but
     * with the stance moved that far the crawl jams (the harness 2026-10-26: 0.03 - 74 of 1368 grid cases, 0.05 - 144,
     * 0.11 - jams of 14 s): 0 = the body origin, until the robot's IMU shows how far forward it really is
     */
    public float legMassShare = 0f;
    /**
     * A stance leg is lifted when it would run out of reach within this time, s.
     * Must be well over 2x swingDuration: a leg may first have to wait for a neighbour's whole swing,
     * then needs its own - lifting later makes the body stop and wait (measured: ~2.5x gives full speed
     * in every direction).
     */
    public float liftAheadTime = 0.8f;
    /** New foothold: this fraction of the way from the neutral point to the edge of reach, against the motion */
    public float footholdFraction = 0.8f;
    /** New foothold at most this far from the leg's neutral point, mm */
    public float maxStepOffset = 35f;
    /**
     * Stroke centring: a new foothold goes as far ahead of the neutral point as the foot was
     * behind it at lift-off, at least maxStepOffset, at most this (mm) - the stance stroke stays centred on
     * the neutral point. Without it, fast walking dragged the feet 50-64 mm behind the neutral points but
     * put them down at most 35 mm ahead: the rear legs ended their strokes almost straight (knee down to the
     * 1 deg limit at 160 mm/s), the front legs close to the body. 0 = off.
     */
    public float maxCenteredStepOffset = 55f;
    /**
     * Speed governor: a stance lasts at least this many swings (0 = off) - see Governor. Sweep (20-120 mm):
     * 2.0 = no stuck case, braking at 160 mm/s 19 % -> 4 %; 1.6: 1 stuck; 1.0-1.3: 20-32.
     * The body goes slower but smoothly instead of stopping and going.
     */
    public float governorK = 2.0f;
    /** Largest body tilt (roll and pitch together), rad */
    public float maxTilt = (float) Math.toRadians(20);
    /**
     * A stance leg's knee stays bent at least this much, rad (0 = only the 1 deg geometric limit) - the body
     * waits rather than straightening it ("not further" - never blocks a knee already straighter), and a leg
     * whose knee would straighten further is due to step; footholds keep it too. At 160 mm/s the rear legs,
     * last in line to step, were dragged to the edge of their reach every cycle (knee 1-3 deg, 50 mm body
     * height). 8 deg costs nothing in the sweep; 10-15 deg stalled at 100-110 mm body height, where the knee
     * is only ~53 deg at the neutral points (6-16 stuck of 6400).
     */
    public float minStanceKnee = (float) Math.toRadians(8);
    /**
     * A stance foot further than this from its neutral point is due to be moved even if the servos
     * still reach - keeps the feet around the body instead of spreading out at the edge of reach,
     * where a leg can neither stay (out of reach soon) nor lift (the rest would tip over), mm
     */
    public float comfortRadius = 60f;
    /**
     * Minimum distance between neighbouring legs seen from above, mm (centre lines - legs are ~20 mm wide)
     */
    public float legClearance = 25f;
    /**
     * Feet stay at least this far from the coxa axis (top view), mm. High up the servos could put a foot
     * under the coxa, even behind it: the coxa angle swings wildly near its axis, the knee then points at a
     * neighbour, and a second, inner part of the reach appears around 60-70 mm body height that made the
     * neutral points jump. Coxa + 20 mm: the tibia can still lean inwards (standing on the tips).
     */
    public float minFootRadius = RobotGeometry.COXA_LENGTH + 20;
    /**
     * Highest body height when walking, mm. Up there the reach left for stepping is a few centimetres
     * (the legs are almost straight) and the planner stalls when turning.
     */
    public float maxBodyHeight = 120f;
    /**
     * Fastest a joint may turn, rad/s (0 = no limit). The servos (Power HD 1810MG) do 60 deg in 0.13 s at
     * 6 V without load (460 deg/s); with the fixed 0.3 s swing the plans asked for 450-700 deg/s, the servos
     * lagged and the steps came out lower than planned. 300 deg/s leaves room for the load. Swings take as
     * long as their joint moves need (at least swingDuration), the body slows down for its stance legs.
     * Off by default: with 300 deg/s the robot stalled every few steps at ~80 mm body height and was much
     * slower; the speed governor (governorK) does the slowing down now - see docs/gait.md.
     */
    public float maxJointSpeed = 0;
    /**
     * With no motion commanded for this long the feet step back to their neutral points, s - long enough
     * that a short pause between joystick moves does not start it
     */
    public float settleDelay = 1.0f;
    /**
     * A foot further than this from its neutral point is moved back when settling, mm - closer than that
     * a step would be a barely visible shuffle
     */
    public float settleTolerance = 6f;
    /**
     * Same while the body goes up or down - the neutral points move with the height, a small tolerance
     * would make the feet step every few millimetres; they are corrected at the end
     */
    public float movingSettleTolerance = 8f;
    /** Settling steps are slower and lower than walking steps - nothing is in a hurry */
    public float settleSwingDuration = 0.5f;
    public float settleStepHeight = 10f;
    /** Limits of how fast the body speeds up and slows down: mm/s^2, rad/s^2, mm/s^2 (height) */
    public float maxAcceleration = 200f;
    public float maxYawAcceleration = 2f;
    public float maxHeightAcceleration = 40f;
    /**
     * Lying down / standing up (and the four legs transitions): body height speed (mm/s), its acceleration
     * (mm/s^2) and the steps' duration (s): 3.7 s from the floor to 50 mm, 4.9 s to 80 - the body mostly speeds up
     * and slows down in each ~20 mm stage, so the acceleration matters most. 150 mm/s^2 is 0.015 g, the steps as
     * long as walking ones.
     */
    public float postureHeightSpeed = 40f;
    public float postureHeightAcceleration = 150f;
    public float postureSwingDuration = 0.3f;
    /** Body (coxa plane) height when lying on the belly, mm - a property of the robot */
    public float restHeight = 20f;
    /** At rest the feet are this far above the floor - the weight is on the belly, mm */
    public float restFootLift = 2f;
    /**
     * Quadruped mode (the front legs up and forward, walking on four, one leg in the air at a time):
     * the neutral points of the four legs left turn towards the front - the middle ones by this, the rear ones by
     * quadRearTurn - and then move together so that their centre is under the centre of mass, rad
     */
    public float quadMiddleTurn = (float) Math.toRadians(30);
    public float quadRearTurn = (float) Math.toRadians(40);
    /** The raised legs' pose: coxa turned towards the front from its centre, femur up from level, knee bend, rad */
    public float raisedCoxaTurn = (float) Math.toRadians(20);
    public float raisedFemur = (float) Math.toRadians(45);
    public float raisedTibia = (float) Math.toRadians(40);
    /** Quadruped mode: the body shifts at least this fast (Crawl, the way into / out of it: shiftBody), mm/s */
    public float quadShiftSpeed = 40f;
    /**
     * The four legs crawl (Crawl): each step the body shifts for quadShiftTime (all four feet down) and a leg swings
     * for swingDuration; every foot stays within quadStride of its neutral point (the command is scaled down to it).
     * The harness (sim/tools/quadsweep.py, 2026-10-24): 45 mm jammed (the shift for a leg took it out of reach), 30 a
     * little, 25 none from 40 to 80 mm high; straight 18-19 mm/s every way, turning in place 0.13 rad/s.
     */
    public float quadShiftTime = 0.3f;
    /**
     * The crawl holds the body still this long after a shift before the leg lifts, s: the robot lifted it the tick the
     * shift ended while the real body, ~0.1-0.15 s behind the commands (the servos), was still on its way - it tipped
     * 5-8 deg towards the lifted leg's corner every step (00072, 2026-10-26). 0 = lift at once (until 2026-10-26)
     */
    public float quadLiftDelay = 0.15f;
    public float quadStride = 25f;
    /**
     * The crawl shifts the body this much further into the triangle than the stability margin needs, mm: 3 (as the
     * reactive crawl's look-ahead) swayed the body further for nothing - more jams, slower turning
     */
    public float quadSwayExtra = 0f;
    /**
     * Body height range on four legs, mm (the way in moves the body into it): the crawl jams from 90 mm up (the
     * harness), 85 now and then, 80 tilted 5 deg; 30 and 120 can't raise the legs.
     */
    public float quadMinHeight = 40f, quadMaxHeight = 75f;
    /** The body tilt (roll and pitch together) on four legs while walking, rad: more jams the crawl (the harness) */
    public float quadWalkTilt = (float) Math.toRadians(5);
    /** Dance: how fast a raised leg's joints follow setRaisedOffset (rad/s) and the body setHeightBob (mm/s) */
    public float raisedOffsetSpeed = 4f;
    public float heightBobSpeed = 100f;
    /** How long raising or lowering a leg takes, s */
    public float raiseDuration = 1.2f;
    /** Raising a leg first lifts the foot straight up this much (lowering: puts it down from there), mm */
    public float raiseLift = 20f;
}
