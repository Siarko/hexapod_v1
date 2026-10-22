package pl.siarko.robot.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.LegMount;
import pl.siarko.robot.RobotGeometry;

import java.util.Arrays;

/**
 * Free gait planner.
 *
 * The robot walks by moving its body - feet on the ground (stance) stay fixed in the world frame,
 * so in each leg's frame they move opposite to the body. Every tick:
 * <ol>
 *     <li>the body moves as far as the command asks, but never so far that a stance foot would leave
 *     its reachable area - it slows down instead (speed scale below 1)</li>
 *     <li>legs in the air (swing) continue towards their new foothold and land</li>
 *     <li>stance legs that will soon run out of reach are lifted - the most urgent first - if no
 *     neighbour is in the air and the remaining feet keep the centre of mass inside the support
 *     polygon with a safety margin</li>
 * </ol>
 * Gait patterns (tripod, wave...) are not programmed, they emerge from these rules.
 *
 * Swing legs move in the body frame, so body motion never pushes them out of reach.
 *
 * The planner works in the level body frame (Frames: the body's position, height and yaw, without its roll and
 * pitch - the floor is at z = -height there): neutral points, footholds, swing paths, the governor. The tilt
 * comes in only where a real leg is concerned - the reach (IK), the clearance between neighbours and the output
 * (footLeg); a level body takes the arithmetic from before the tilt existed.
 *
 * Units: mm, mm/s, radians, rad/s, seconds. No allocations after construction (ESP32 friendly).
 */
public class GaitPlanner {

    /**
     * STANCE: the foot on the ground. SWING: stepping. RAISED: out of the gait, off the ground (quadruped mode: the
     * front legs) - on its way up, held up, or on its way down to a foothold.
     */
    public enum Phase {STANCE, SWING, RAISED}

    /**
     * RESTING: lying on the floor, legs pointing straight out sideways (parallel to each other), feet just
     * above the floor - the body rests on its belly. STANDING: walking. Motion commands are ignored outside
     * STANDING. The transitions go in stages of ~STAGE_HEIGHT: every foot steps to the neutral point of the
     * next stage height (and coxa direction, blended between sideways and the coxa centre), then the body
     * moves to that height on the planted feet. The feet never slide - the legs never carry the body far
     * from a comfortable pose (one big height change on splayed legs bent the servos and dragged the feet
     * on the real robot). A stage's foothold is reachable over the whole stage (at its start and end
     * height) and no further out than TRANSITION_RADIUS (less torque when the body is low). Loaded legs
     * keep the walking coxa direction (most room between the legs); the far, sideways rest points are
     * reached only in the air while the belly carries the body: standing up first pulls the hovering feet
     * in, lying down spreads them out only after the belly is down.
     * RAISING_LEGS / LOWERING_LEGS: into / out of the quadruped mode (setQuadruped), standing - see updatePosture.
     */
    public enum Posture {RESTING, STANDING_UP, STANDING, LYING_DOWN, RAISING_LEGS, LOWERING_LEGS}

    /** Iterations of every bisection search - 2^-12 of the searched range */
    private static final int SEARCH_ITERATIONS = 12;
    /** Longest distance searched along a ray when looking for the edge of a leg's reach, mm */
    private static final float RAY_LENGTH = 150;
    private static final float MIN_BODY_HEIGHT = 5;
    private static final float EPSILON = 1e-4f;
    /** A posture transition counts as at its target height within this, mm */
    private static final float HEIGHT_TOLERANCE = 0.05f;
    /**
     * Height change per posture transition stage (one step of every foot each), mm, and stage count limits:
     * 20 -> 50 mm is two stages - feet in and up half way, then the walking footholds and up the rest
     */
    private static final float STAGE_HEIGHT = 20;
    private static final int MIN_STAGES = 2;
    private static final int MAX_STAGES = 4;
    /** A posture stepping step that makes no progress for this long goes on anyway, s */
    private static final float STEP_TIMEOUT = 3;
    /**
     * Loaded transition footholds: the middle of the reach common to the stage's start and end height,
     * but not further out than this (less torque when the body is low), mm
     */
    private static final float TRANSITION_RADIUS = 115;
    /** More than settleTolerance: a foot left within the tolerance of its foothold stays reachable */
    private static final float TRANSITION_MARGIN = 8;

    /**
     * Plans keep this far from the hard servo limits, radians - absorbs rounding at the edge of reach
     * (and on the real robot: servo inaccuracy)
     */
    private static final float SERVO_MARGIN = (float) Math.toRadians(1);
    /**
     * How far ahead legs look when estimating when they will run out of room, s - beyond
     * liftAheadTime the exact value does not matter
     */
    private static final float URGENCY_HORIZON = 1.5f;
    /**
     * Step of that look-ahead, s. Marching instead of a plain bisection: at low body heights a foot
     * path can leave the reachable area for a moment and come back, which bisection would miss.
     */
    private static final float URGENCY_STEP = 0.1f;
    /** Bisection steps of timeToLimit: 3 ms is plenty to order the legs (12 made the slowest ticks on the ESP32) */
    private static final int URGENCY_SEARCH_ITERATIONS = 5;
    /** Speed of the automatic body shift towards the remaining feet before a leg can be lifted, mm/s */
    private static final float BODY_SHIFT_SPEED = 20;
    /** A swing leg held this many ticks by a neighbour in its way picks a new foothold */
    private static final int SWING_HOLD_REPLAN_TICKS = 3;
    /**
     * A stance foot goes at most this far beyond comfortRadius from its neutral point - further the body waits,
     * mm. comfortRadius alone only made a leg urgent: at 160 mm/s and 80 mm body height the body dragged two
     * neighbours that couldn't step to ~95 mm, where one found no foothold and the other could not be lifted
     * (the robot stalled every few steps - user, 2026-10-19).
     */
    private static final float STANCE_OFFSET_MARGIN = 10;
    /** Raising a leg: this share of the way lifts the foot straight up, the rest turns the joints to the raised pose */
    private static final float RAISE_LIFT_SHARE = 0.25f;
    /** On four legs the body shifts this much further than minStabilityMargin needs before a lift, mm */
    private static final float SWAY_EXTRA = 3;
    /** Below this body speed (mm/s) the crawl order is the one for turning in place */
    private static final float CRAWL_MIN_SPEED = 2;
    /** sin 45 deg: |sin 2 x direction| above it = within 22.5 deg of a diagonal */
    private static final float DIAGONAL_SIN = 0.7071f;
    /** Speed scale below this: the body is blocked, waiting for the legs */
    private static final float BLOCKED_SCALE = 0.05f;
    /** Below this rotation (rad) a body move is a straight line - the arc formula would divide by ~0 */
    private static final float ARC_MIN_TURN = 1e-4f;
    /** reachRange: coarse scan step when looking for a reachable sample, samples (4 mm) */
    private static final int REACH_COARSE_STEP = 8;
    /**
     * Lift over a swing: t (1 - t) (2 - t) scaled to a peak of 1 (3 sqrt(3) / 2) - smooth like a parabola,
     * but up ~30 % faster after lift-off and highest at 42 % of the swing (catches less on a soft floor)
     */
    private static final float LIFT_SHAPE = 2.5980762f;
    /** Settling (and posture) steps are this much lower than walking steps, but at least settleStepHeight, mm */
    private static final float SETTLE_STEP_LOWER = 5;
    /** maxStepHeight searches up to this, mm */
    private static final float MAX_STEP_SEARCH = 60;
    /** Peak / average speed of the swing's horizontal move (smoothstep) */
    private static final float SWING_MOVE_PEAK = 1.5f;
    /** Peak / average speed of the lift right after lift-off: d/dt of LIFT_SHAPE t (1 - t) (2 - t) at 0 */
    private static final float SWING_LIFT_PEAK = 2 * LIFT_SHAPE;

    // --- tuning ---
    /** How long a leg is in the air, s */
    private float swingDuration = 0.3f;
    /** How high the foot is lifted, mm */
    private float stepHeight = 15f;
    /** Required distance of the centre of mass from the support polygon edge, mm */
    private float minStabilityMargin = 10f;
    /**
     * minStabilityMargin on four legs, mm - every lift there needs a body shift of about this much (user 2026-10-22:
     * 10 made the body step back before every middle leg; "I want to see what happens" - the real centre of mass
     * with the front legs up is not measured yet)
     */
    private float quadStabilityMargin = 5f;
    /**
     * A stance leg is lifted when it would run out of reach within this time, s.
     * Must be well over 2x swingDuration: a leg may first have to wait for a neighbour's whole swing,
     * then needs its own - lifting later makes the body stop and wait (measured: ~2.5x gives full speed
     * in every direction).
     */
    private float liftAheadTime = 0.8f;
    /** New foothold: this fraction of the way from the neutral point to the edge of reach, against the motion */
    private float footholdFraction = 0.8f;
    /** New foothold at most this far from the leg's neutral point, mm */
    private float maxStepOffset = 35f;
    /**
     * Stroke centring (2026-10-19): a new foothold goes as far ahead of the neutral point as the foot was
     * behind it at lift-off, at least maxStepOffset, at most this (mm) - the stance stroke stays centred on
     * the neutral point. Without it, fast walking dragged the feet 50-64 mm behind the neutral points but
     * put them down at most 35 mm ahead: the rear legs ended their strokes almost straight (knee down to the
     * 1 deg limit at 160 mm/s), the front legs close to the body. 0 = off (the old behaviour).
     */
    private float maxCenteredStepOffset = 55f;
    /**
     * Speed governor: a stance lasts at least this many swings (0 = off) - see governor(). Sweep 2026-10-19
     * (20-120 mm): 2.0 = no stuck case, braking at 160 mm/s 19 % -> 4 %; 1.6: 1 stuck; 1.0-1.3: 20-32.
     * The body goes slower but smoothly instead of stopping and going.
     */
    private float governorK = 2.0f;
    /** Largest body tilt (roll and pitch together), rad - user 2026-10-19: 20 deg to start with */
    private float maxTilt = (float) Math.toRadians(20);
    /**
     * A stance leg's knee stays bent at least this much, rad (0 = only the 1 deg geometric limit) - the body
     * waits rather than straightening it ("not further" - never blocks a knee already straighter), and a leg
     * whose knee would straighten further is due to step; footholds keep it too. At 160 mm/s the rear legs,
     * last in line to step, were dragged to the edge of their reach every cycle (knee 1-3 deg, 50 mm body
     * height). 8 deg costs nothing in the sweep; 10-15 deg stalled at 100-110 mm body height, where the knee
     * is only ~53 deg at the neutral points (6-16 stuck of 6400).
     */
    private float minStanceKnee = (float) Math.toRadians(8);
    /**
     * A stance foot further than this from its neutral point is due to be moved even if the servos
     * still reach - keeps the feet around the body instead of spreading out at the edge of reach,
     * where a leg can neither stay (out of reach soon) nor lift (the rest would tip over), mm
     */
    private float comfortRadius = 60f;
    /**
     * Minimum distance between neighbouring legs seen from above, mm (centre lines - legs are ~20 mm wide)
     */
    private float legClearance = 25f;
    /**
     * Feet stay at least this far from the coxa axis (top view), mm. High up the servos could put a foot
     * under the coxa, even behind it: the coxa angle swings wildly near its axis, the knee then points at a
     * neighbour, and a second, inner part of the reach appears around 60-70 mm body height that made the
     * neutral points jump. Coxa + 20 mm: the tibia can still lean inwards (standing on the tips).
     */
    private float minFootRadius = RobotGeometry.COXA_LENGTH + 20;
    /**
     * Highest body height when walking, mm. Up there the reach left for stepping is a few centimetres
     * (the legs are almost straight) and the planner stalls when turning (120 since 2026-10-19, user; was 110).
     */
    private float maxBodyHeight = 120f;
    /**
     * Fastest a joint may turn, rad/s (0 = no limit). The servos (Power HD 1810MG) do 60 deg in 0.13 s at
     * 6 V without load (460 deg/s); with the fixed 0.3 s swing the plans asked for 450-700 deg/s, the servos
     * lagged and the steps came out lower than planned. 300 deg/s leaves room for the load. Swings take as
     * long as their joint moves need (at least swingDuration), the body slows down for its stance legs.
     * Off by default since 2026-10-19: with 300 deg/s the robot stalled every few steps at ~80 mm body height
     * and was much slower (user) - to be redone with a speed governor, see docs/gait.md.
     */
    private float maxJointSpeed = 0;
    /**
     * With no motion commanded for this long the feet step back to their neutral points, s - long enough
     * that a short pause between joystick moves does not start it
     */
    private float settleDelay = 1.0f;
    /**
     * A foot further than this from its neutral point is moved back when settling, mm - closer than that
     * a step would be a barely visible shuffle
     */
    private float settleTolerance = 6f;
    /**
     * Same while the body goes up or down - the neutral points move with the height, a small tolerance
     * would make the feet step every few millimetres; they are corrected at the end
     */
    private float movingSettleTolerance = 8f;
    /** Settling steps are slower and lower than walking steps - nothing is in a hurry */
    private float settleSwingDuration = 0.5f;
    private float settleStepHeight = 10f;
    /** Limits of how fast the body speeds up and slows down: mm/s^2, rad/s^2, mm/s^2 (height) */
    private float maxAcceleration = 200f;
    private float maxYawAcceleration = 2f;
    private float maxHeightAcceleration = 40f;
    /**
     * Lying down / standing up (and the four legs transitions): body height speed (mm/s), its acceleration
     * (mm/s^2) and the steps' duration (s) - user 2026-10-22 "faster standing up and lying down": 15 mm/s,
     * 40 mm/s^2 and 0.5 s took 6.3 s from the floor to 50 mm, 8.8 s to 80 (the body mostly speeding up and slowing
     * down in each ~20 mm stage); now 3.7 / 4.9 s. 150 mm/s^2 is 0.015 g, the steps as long as walking ones.
     */
    private float postureHeightSpeed = 40f;
    private float postureHeightAcceleration = 150f;
    private float postureSwingDuration = 0.3f;
    /** Body (coxa plane) height when lying on the belly, mm - a property of the robot */
    private float restHeight = 20f;
    /** At rest the feet are this far above the floor - the weight is on the belly, mm */
    private float restFootLift = 2f;
    /**
     * Quadruped mode (user 2026-10-22: the front legs up and forward, walking on four, one leg in the air at a time):
     * the neutral points of the four legs left turn towards the front - the middle ones by this, the rear ones by
     * quadRearTurn - and then move together so that their centre is under the centre of mass, rad
     */
    private float quadMiddleTurn = (float) Math.toRadians(30);
    private float quadRearTurn = (float) Math.toRadians(40);
    /** The raised legs' pose: coxa turned towards the front from its centre, femur up from level, knee bend, rad */
    private float raisedCoxaTurn = (float) Math.toRadians(20);
    private float raisedFemur = (float) Math.toRadians(45);
    private float raisedTibia = (float) Math.toRadians(40);
    /**
     * Quadruped mode: the body shifts this fast before a leg can be lifted (mm/s), and the speed governor wants a
     * stance of at least this many swings (governorK on six legs) - each leg waits for three others' swings and
     * shifts
     */
    private float quadShiftSpeed = 40f;
    private float quadGovernorK = 8f;
    /**
     * Body height range on four legs, mm (the way in moves the body into it). Sweep 2026-10-22, every 45 deg, 40 mm/s:
     * 40-100 every way (20-37 mm/s); 110 only sideways, 30 and 120 can't raise the legs.
     */
    private float quadMinHeight = 40f, quadMaxHeight = 100f;
    /** liftAheadTime on four legs: a leg may first wait for the body to shift, s */
    private float quadLiftAheadTime = 1.5f;
    /** Dance: how fast a raised leg's joints follow setRaisedOffset (rad/s) and the body setHeightBob (mm/s) */
    private float raisedOffsetSpeed = 4f;
    private float heightBobSpeed = 100f;
    /** How long raising or lowering a leg takes, s */
    private float raiseDuration = 1.2f;
    /** Raising a leg first lifts the foot straight up this much (lowering: puts it down from there), mm */
    private float raiseLift = 20f;

    private final LegKinematics kinematics;
    private final LegMount[] legs;
    private final int legCount;

    // --- state ---
    private final BodyPose pose = new BodyPose();
    private final Phase[] phase;
    /** Valid for stance legs: fixed foot position on the ground */
    private final float[][] footWorld;
    /** Current foot position in the level body frame - all legs */
    private final float[][] footBody;
    /** Current foot position in each leg's frame - input for IK */
    private final float[][] footLeg;
    private final float[][] swingStart;
    private final float[][] swingTarget;
    private final float[] swingProgress;
    private final float[] swingLift;
    /** Duration of the current swing of each leg, s */
    private final float[] swingTime;
    /** The shortest it was allowed to take (swingDuration or settleSwingDuration) - for a replan */
    private final float[] swingMinTime;
    /** Duration of each leg's last walking swing, s (0 = none yet) */
    private final float[] walkSwingTime;
    /** How far behind its neutral point (along the foot's motion) each leg was last lifted, mm */
    private final float[] liftBehind;
    /** The swing puts the foot straight down where it was held (putDown) */
    private final boolean[] swingDown;
    /** Joint angles of each leg's current foot position (coxa, femur, tibia) - the joint speed limit */
    private final float[][] jointNow;
    /** Neutral foot points (level body frame) for the body height and tilt they were computed at */
    private final float[][] neutral;
    private float neutralHeight = Float.NaN;
    private float neutralRoll = Float.NaN, neutralPitch = Float.NaN;
    private final int[] swingHeldTicks;
    /** Legs the quadruped mode raises: the front pair (the largest mount y) */
    private final int raiseMask;
    /** Quadruped mode wanted (setQuadruped) / in it (the legs of raiseMask held up, STANDING) */
    private boolean quadWanted = false, quad = false;
    /** lieDown() in the quadruped mode: lie down once the legs are down */
    private boolean lieDownPending = false;
    /** The neutral points of the four legs stance (and the raised legs' own ones, where they are put down) */
    private boolean quadNeutral = false;
    private boolean neutralCachedQuad = false;
    /** swayNeed: the direction of the shift (world frame) */
    private float swayX, swayY;
    /** On four legs a due leg waits for the body shift: the body does not follow the command meanwhile */
    private boolean swayHold = false;
    /** On four legs: the leg the body shifts for (-1 = none) and the last leg of the crawl that stepped */
    private int swayLeg = -1;
    private int crawlLast = -1;
    /** crawlNext scratch: the four legs, their position along the motion and side of it, the order */
    private final int[] crawlLegs = new int[4];
    private final float[] crawlKey = new float[4];
    private final float[] crawlSide = new float[4];
    private final int[] crawlOrder = new int[4];
    /**
     * Dance (setRaisedOffset, setHeightBob): the raised legs' joints turned from the raised pose (rad, coxa / femur /
     * tibia) - wanted and now (rate limited) - and the body height moved from its base (mm), wanted and now
     */
    private final float[][] raisedOffsetWanted;
    private final float[][] raisedOffset;
    private float heightBobWanted = 0, heightBob = 0;
    /** How far shiftBody moved the body since the last motion command (level body frame), mm - see settleShifting */
    private float bodyShiftX, bodyShiftY;
    /** RAISED legs: 0 = on the ground .. 1 = held up; direction +1 raising, -1 lowering, 0 still */
    private final float[] raiseProgress;
    private final int[] raiseDirection;
    /** RAISED legs: the foot on the ground where the path starts / ends and above it (level body frame) */
    private final float[][] raiseGround;
    private final float[][] raiseLifted;
    /** RAISED legs: joint angles at raiseLifted (coxa, femur, tibia) - the path turns them to the raised pose */
    private final float[][] raiseFrom;
    /** reachRange: middle of the last range found for each leg, in samples (-1 = none) - only a starting point */
    private final int[] reachHint;

    /** Velocity the body moves with: the command, limited in acceleration */
    private float commandVx, commandVy, commandYawRate;
    /** Body height speed, mm/s, limited in acceleration */
    private float heightSpeed = 0;
    /** The last height change was cut short by a leg's reach */
    private boolean heightLimited = false;
    /** How long no motion has been commanded, s */
    private float idleTime = 0;
    private float lastDt = 0;
    private Posture posture = Posture.STANDING;
    /** Step within a posture transition, see updatePosture */
    private int postureStep = 0;
    /** Time spent in the current posture step, s */
    private float postureStepTime = 0;
    private float standHeight;
    /**
     * Neutral points: for this body height (NaN = the current one) and coxa direction, blended from
     * 0 = straight out sideways (rest) to 1 = the coxa centre (walking)
     */
    private float neutralSpecHeight = Float.NaN;
    private float neutralBlend = 1;
    /** Loaded transition stage: the foothold for a stage from neutralSpecFrom to neutralSpecHeight */
    private boolean neutralTransition = false;
    private float neutralSpecFrom = Float.NaN;
    /** What the cached neutral points were computed for */
    private float neutralCachedSpec = Float.NaN;
    private float neutralCachedBlend = 1;
    private boolean neutralCachedTransition = false;
    private float neutralCachedFrom = Float.NaN;
    /** Posture transition stages: from start to end height in stageCount equal steps */
    private int stage, stageCount;
    private float stageStartHeight, stageEndHeight;
    private float speedScale = 1;
    /** Body tilt wanted (setBodyTilt), rad */
    private float tiltRoll = 0, tiltPitch = 0;
    /** How fast the body tilts, rad/s */
    private static final float TILT_RATE = (float) Math.toRadians(45);
    /** Bisection steps of a tilt step blocked by the reach: 1/64 of a step is enough (12 made slow ticks on the ESP32) */
    private static final int TILT_SEARCH_ITERATIONS = 6;
    /** The neutral points and the governor's limit are found again when the tilt changes by this, rad */
    private static final float SAME_TILT = (float) Math.toRadians(1);
    /** A leg that blocks levelling steps only if its neutral point is at least this far, mm (else it would not help) */
    private static final float SETTLE_MIN_OFFSET = 2;
    /**
     * The body's tilt (pose.roll / pitch) and a candidate pose's; the reach checks use reachTilt - the candidate's
     * inside isFeasible, the pose's everywhere else
     */
    private final Tilt poseTilt = new Tilt();
    private final Tilt candidateTilt = new Tilt();
    private Tilt reachTilt = poseTilt;
    private static final Tilt LEVEL = new Tilt();
    /**
     * Levelling is blocked by this stance leg (-1 = not blocked): the feet stepped while the body was tilted and
     * this one would leave its reach - it steps to its neutral point (walking: as the most urgent leg)
     */
    private int tiltBlockingLeg = -1;
    /** The stance leg that made the last isFeasible false (-1: something else - clearance, stability) */
    private int infeasibleLeg = -1;
    /** Governor: its share of the command, the cached limit (NaN = none) and what it was found for */
    private float governorScale = 1;
    private float governorCachedLimit = Float.NaN;
    private final float[] governorDir = new float[3];
    private float governorHeight = 0;
    private float governorRoll = 0, governorPitch = 0;
    private float governorStepHeight = 0;
    private int governorTicks = 0;
    /** A limit being found, one leg per tick: the next leg (-1 = none), the minimum so far, for what */
    private int governorLeg = -1;
    private float governorPartial = Float.POSITIVE_INFINITY;
    private final float[] governorNext = new float[3];
    private float governorNextHeight = 0;
    private float governorNextRoll = 0, governorNextPitch = 0;
    private final float[] governorFrom = new float[3];
    private final float[] governorTo = new float[3];
    /** mm: a turn counts as this much speed per rad/s */
    private static final float GOVERNOR_YAW_RADIUS = 100;
    /** cos 3 deg */
    private static final float GOVERNOR_SAME_DIRECTION = 0.9986f;
    private static final float GOVERNOR_SAME_HEIGHT = 2;
    private static final int GOVERNOR_PERIOD = 5;
    private float stabilityMargin = 0;

    // --- scratch ---
    private final BodyPose candidate = new BodyPose();
    private final JointAngles angles = new JointAngles();
    private final float[] point = new float[3];
    private final float[] point2 = new float[3];
    private final float[] urgency;
    private final boolean[] considered;
    /** liftLegs: urgent legs that wait for a neighbour to land - their other neighbours let them go first */
    private final boolean[] waiting;
    private final SupportPolygon polygon;
    private final LegClearance clearance;
    private final float[][] candidateFoot;
    private final JointAngles startAngles = new JointAngles();
    private final JointAngles targetAngles = new JointAngles();
    private final JointAngles fromAngles = new JointAngles();
    private final JointAngles toAngles = new JointAngles();
    private final float[] desired = new float[3];
    private final float[] nextSwing = new float[3];
    private final float[] footI = new float[3];
    private final float[] footNeighbour = new float[3];
    private final float[] range = new float[2];
    private final float[] range2 = new float[2];
    private final float[] tilted = new float[3];
    private final float[] tiltedJ = new float[3];
    private final float[] bodyI = new float[3];

    /**
     * A body tilt for the level frame <-> body frame step: cosines and sines of roll and pitch, found again only
     * when the angles change (the reach checks use them hundreds of times per tick)
     */
    private static final class Tilt {
        float roll = 0, pitch = 0;
        boolean level = true;
        float cr = 1, sr = 0, cp = 1, sp = 0;

        void set(float roll, float pitch) {
            if (roll == this.roll && pitch == this.pitch) {
                return;
            }
            this.roll = roll;
            this.pitch = pitch;
            level = roll == 0 && pitch == 0;
            cr = (float) Math.cos(roll);
            sr = (float) Math.sin(roll);
            cp = (float) Math.cos(pitch);
            sp = (float) Math.sin(pitch);
        }
    }

    public GaitPlanner() {
        this(LegKinematics.DEFAULT, RobotGeometry.LEGS);
    }

    public GaitPlanner(LegKinematics kinematics, LegMount[] legs) {
        this.kinematics = kinematics;
        this.legs = legs;
        this.legCount = legs.length;
        this.phase = new Phase[legCount];
        this.footWorld = new float[legCount][3];
        this.footBody = new float[legCount][3];
        this.footLeg = new float[legCount][3];
        this.swingStart = new float[legCount][3];
        this.swingTarget = new float[legCount][3];
        this.swingProgress = new float[legCount];
        this.swingLift = new float[legCount];
        this.swingTime = new float[legCount];
        this.swingMinTime = new float[legCount];
        this.walkSwingTime = new float[legCount];
        this.liftBehind = new float[legCount];
        this.swingDown = new boolean[legCount];
        this.jointNow = new float[legCount][3];
        this.swingHeldTicks = new int[legCount];
        this.reachHint = new int[legCount];
        Arrays.fill(reachHint, -1);
        this.raiseProgress = new float[legCount];
        this.raiseDirection = new int[legCount];
        this.raiseGround = new float[legCount][3];
        this.raiseLifted = new float[legCount][3];
        this.raiseFrom = new float[legCount][3];
        this.raisedOffsetWanted = new float[legCount][3];
        this.raisedOffset = new float[legCount][3];
        float front = -Float.MAX_VALUE;
        for (LegMount mount : legs) {
            front = Math.max(front, mount.y);
        }
        int mask = 0;
        for (int i = 0; i < legCount; i++) {
            if (legs[i].y == front) {
                mask |= 1 << i;
            }
        }
        this.raiseMask = mask;
        this.neutral = new float[legCount][3];
        this.urgency = new float[legCount];
        this.considered = new boolean[legCount];
        this.waiting = new boolean[legCount];
        this.polygon = new SupportPolygon(legCount);
        this.clearance = new LegClearance(kinematics, RobotGeometry.COXA_LENGTH, RobotGeometry.FEMUR_LENGTH);
        this.candidateFoot = new float[legCount][3];
    }

    /**
     * Stand at the world origin: body at the given height, every foot at its neutral point.
     */
    public void reset(float bodyHeight) {
        posture = Posture.STANDING;
        quadWanted = quad = quadNeutral = lieDownPending = swayHold = false;
        swayLeg = crawlLast = -1;
        heightBob = heightBobWanted = 0;
        for (int i = 0; i < legCount; i++) {
            for (int j = 0; j < 3; j++) {
                raisedOffset[i][j] = raisedOffsetWanted[i][j] = 0;
            }
        }
        bodyShiftX = bodyShiftY = 0;
        neutralSpecHeight = Float.NaN;
        neutralBlend = 1;
        neutralTransition = false;
        heightSpeed = 0;
        pose.set(0, 0, bodyHeight, 0);
        poseTilt.set(0, 0);
        tiltRoll = tiltPitch = 0;
        tiltBlockingLeg = -1;
        for (int i = 0; i < legCount; i++) {
            neutralPoint(i, point);
            Frames.levelToWorld(pose, point[0], point[1], point[2], footWorld[i]);
            phase[i] = Phase.STANCE;
            liftBehind[i] = 0;
        }
        commandVx = commandVy = commandYawRate = 0;
        idleTime = 0;
        speedScale = 1;
        updateFeet();
        stabilityMargin = currentStabilityMargin();
    }

    /** Lie on the floor in the rest pose (restHeight), as if lying down had just finished */
    public void resetResting() {
        reset(restHeight - restFootLift);
        posture = Posture.RESTING;
        setRestNeutral();
        for (int i = 0; i < legCount; i++) {
            neutralPoint(i, point);
            Frames.levelToWorld(pose, point[0], point[1], point[2], footWorld[i]);
        }
        updateFeet();
        stabilityMargin = currentStabilityMargin();
    }

    /** Get up from RESTING (or stop lying down) to the given body height, mm */
    public void standUp(float bodyHeight) {
        lieDownPending = false;
        standHeight = Math.min(bodyHeight, maxBodyHeight);
        if (posture == Posture.RESTING || posture == Posture.LYING_DOWN) {
            posture = Posture.STANDING_UP;
            setStep(0);
        }
    }

    /**
     * Stop and lie down on the floor (from STANDING or while standing up). In the quadruped mode (or on the way
     * into / out of it) the raised legs are put down first, the mode is left.
     */
    public void lieDown() {
        if (quad || posture == Posture.RAISING_LEGS || posture == Posture.LOWERING_LEGS) {
            quadWanted = false;
            lieDownPending = true;
            return;
        }
        if (posture == Posture.STANDING || posture == Posture.STANDING_UP) {
            posture = Posture.LYING_DOWN;
            setStep(0);
        }
    }

    public Posture getPosture() {
        return posture;
    }

    /**
     * Walk on four legs (true): standing, the four legs left step to their quadruped neutral points, then the
     * front legs go up one after the other and stay there (raisedCoxaTurn, raisedFemur, raisedTibia) - or back on
     * six (false): the front legs down one after the other, then every foot to the six legs neutral points. Asked
     * while lying or standing up: it happens once standing. A transition always finishes; the other one follows.
     */
    public void setQuadruped(boolean on) {
        quadWanted = on;
        if (on) {
            lieDownPending = false;
        }
    }

    /** In the quadruped mode: the front legs held up (STANDING) */
    public boolean isQuadruped() {
        return quad;
    }

    public boolean isQuadrupedWanted() {
        return quadWanted;
    }

    public void tick(float dt, float vx, float vy, float yawRate) {
        tick(dt, vx, vy, 0, yawRate);
    }

    /**
     * Advance the simulation.
     *
     * @param dt      seconds since the last tick
     * @param vx      body velocity along body X, mm/s
     * @param vy      body velocity along body Y, mm/s
     * @param vz      body height change, mm/s
     * @param yawRate body rotation speed, rad/s (counter-clockwise seen from above)
     */
    public void tick(float dt, float vx, float vy, float vz, float yawRate) {
        lastDt = dt;
        boolean standing = posture == Posture.STANDING;
        // the tilt first (user 2026-10-20: it has priority), walking takes the reach left; the posture
        // transitions level the body first
        tilt(dt, standing ? tiltRoll : 0, standing ? tiltPitch : 0);
        if (standing) {
            governorScale = governor(vx, vy, yawRate);
            vx *= governorScale;
            vy *= governorScale;
            yawRate *= governorScale;
        } else {
            governorScale = 1;
        }
        accelerate(dt, standing ? vx : 0, standing ? vy : 0, standing ? yawRate : 0);
        heightSpeed = approach(heightSpeed, standing ? vz : postureHeightSpeed(),
                (standing ? maxHeightAcceleration : postureHeightAcceleration) * dt);

        heightLimited = false;
        if (heightSpeed != 0) {
            moveHeight(dt * heightSpeed);
        }
        if (heightBob != 0 || heightBobWanted != 0) {
            moveHeightBob(dt);
        }
        moveBody(dt);
        advanceSwings(dt);
        advanceRaised(dt);
        if (isMovingCommanded()) {
            idleTime = 0;
            bodyShiftX = bodyShiftY = 0;
            liftLegs(dt);
        } else {
            idleTime += dt;
            swayLeg = -1;
            if (shouldSettle()) {
                settleLegs();
            }
        }
        updatePosture();
        updateFeet();
        stabilityMargin = currentStabilityMargin();
    }

    /**
     * Body tilt towards (roll, pitch) by at most TILT_RATE, as far as isFeasible allows (stance feet reachable,
     * clear of the neighbours...) - levelling too: the feet may have stepped since the body tilted.
     */
    private void tilt(float dt, float roll, float pitch) {
        if (pose.roll == roll && pose.pitch == pitch) {
            tiltBlockingLeg = -1;
            return;
        }
        // straight towards the target (both angles together), at most TILT_RATE
        float step = TILT_RATE * dt;
        float dr = roll - pose.roll, dp = pitch - pose.pitch;
        float distance = (float) Math.sqrt(dr * dr + dp * dp);
        float nextRoll = roll, nextPitch = pitch;
        if (distance > step) {
            nextRoll = pose.roll + dr * step / distance;
            nextPitch = pose.pitch + dp * step / distance;
        }
        currentStabilityMargin(); // builds the support polygon used by isFeasible
        tiltBlockingLeg = -1;
        if (!isTiltFeasible(nextRoll, nextPitch)) {
            if (roll == 0 && pitch == 0 && infeasibleLeg >= 0 && neutralOffset(infeasibleLeg) > SETTLE_MIN_OFFSET) {
                tiltBlockingLeg = infeasibleLeg;
            }
            // beyond the reach: towards the furthest feasible tilt on the way from level to the candidate - the
            // body slides along the edge of its reach towards the target (a step towards a target beyond it used
            // to find nothing feasible and the body stuck, user 2026-10-19)
            float lo = 0, hi = 1;
            for (int i = 0; i < TILT_SEARCH_ITERATIONS; i++) {
                float mid = (lo + hi) / 2;
                if (isTiltFeasible(nextRoll * mid, nextPitch * mid)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            // at most a step from here, and only as far as feasible on the way (the way from level is not
            // always feasible now: the feet may have stepped while the body was tilted)
            float aimRoll = nextRoll * lo, aimPitch = nextPitch * lo;
            dr = aimRoll - pose.roll;
            dp = aimPitch - pose.pitch;
            distance = (float) Math.sqrt(dr * dr + dp * dp);
            if (distance > step) {
                dr *= step / distance;
                dp *= step / distance;
            }
            lo = 0;
            hi = 1;
            if (!isTiltFeasible(pose.roll + dr, pose.pitch + dp)) {
                for (int i = 0; i < TILT_SEARCH_ITERATIONS; i++) {
                    float mid = (lo + hi) / 2;
                    if (isTiltFeasible(pose.roll + dr * mid, pose.pitch + dp * mid)) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
            } else {
                lo = 1;
            }
            nextRoll = pose.roll + dr * lo;
            nextPitch = pose.pitch + dp * lo;
        }
        pose.roll = nextRoll;
        pose.pitch = nextPitch;
        poseTilt.set(pose.roll, pose.pitch);
    }

    private boolean isTiltFeasible(float roll, float pitch) {
        candidate.set(pose);
        candidate.roll = roll;
        candidate.pitch = pitch;
        return isFeasible(candidate);
    }

    /** Body velocity towards the command, changing by at most the acceleration limits */
    private void accelerate(float dt, float vx, float vy, float yawRate) {
        float dx = vx - commandVx, dy = vy - commandVy;
        float change = (float) Math.sqrt(dx * dx + dy * dy);
        float limit = maxAcceleration * dt;
        if (change <= limit) {
            commandVx = vx;
            commandVy = vy;
        } else {
            commandVx += dx * limit / change;
            commandVy += dy * limit / change;
        }
        commandYawRate = approach(commandYawRate, yawRate, maxYawAcceleration * dt);
    }

    /** value moved towards target by at most step */
    private static float approach(float value, float target, float step) {
        if (Math.abs(target - value) <= step) {
            return target;
        }
        return value + (target > value ? step : -step);
    }

    /**
     * Height speed a posture transition wants: towards its target height, slowing down to arrive
     * without overshooting (v = sqrt(2 a d)); 0 when there or not moving the body.
     */
    private float postureHeightSpeed() {
        float target = postureTargetHeight();
        if (Float.isNaN(target)) {
            return 0;
        }
        float distance = target - pose.z;
        if (Math.abs(distance) < HEIGHT_TOLERANCE) {
            return 0;
        }
        float speed = Math.min(postureHeightSpeed, (float) Math.sqrt(2 * postureHeightAcceleration * Math.abs(distance)));
        return distance > 0 ? speed : -speed;
    }

    /** NaN: the current step does not move the body */
    private float postureTargetHeight() {
        switch (posture) {
            case LYING_DOWN:
                return postureStep == 2 ? stageHeight() : postureStep == 3 ? restHeight - restFootLift : Float.NaN;
            case STANDING_UP:
                return postureStep == 2 ? stageHeight() : Float.NaN;
            case RAISING_LEGS:
                return postureStep == 0 ? quadEntryHeight() : Float.NaN;
            default:
                return Float.NaN;
        }
    }

    /** Standing still: after settleDelay. Posture transitions: in their stepping steps */
    private boolean shouldSettle() {
        if (tiltBlockingLeg >= 0) {
            return true;
        }
        switch (posture) {
            case STANDING:
                // not while the stick tilts the body: the neutral points move with the tilt, the feet would
                // shuffle (standing tilted they stay put as before 2026-10-20)
                return idleTime > settleDelay && tiltRoll == 0 && tiltPitch == 0;
            case LYING_DOWN:
                return postureStep == 1 || postureStep == 4;
            case STANDING_UP:
                return postureStep == 1 || postureStep == 3;
            case RAISING_LEGS:
                return postureStep == 1;
            case LOWERING_LEGS:
                return postureStep == 2;
            default:
                return false;
        }
    }

    private void setStep(int step) {
        postureStep = step;
        postureStepTime = 0;
    }

    /**
     * A stepping step that can't finish (a foothold blocked by a neighbour that is already where it
     * should be) must not keep the robot stepping forever: after STEP_TIMEOUT with no leg in the air the
     * transition goes on with the footholds as they are
     */
    private boolean isSteppingStuck() {
        if (postureStepTime < STEP_TIMEOUT) {
            return false;
        }
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.SWING || phase[i] == Phase.RAISED && raiseDirection[i] != 0) {
                return false;
            }
        }
        return true;
    }

    /** The rest points: straight out sideways, middle of the reach at restHeight - only ever reached unloaded */
    private void setRestNeutral() {
        neutralSpecHeight = restHeight;
        neutralBlend = 0;
        neutralTransition = false;
    }

    /** Plan the stages from fromHeight to toHeight */
    private void startStages(float fromHeight, float toHeight) {
        stageStartHeight = fromHeight;
        stageEndHeight = toHeight;
        stageCount = (int) Math.ceil(Math.abs(toHeight - fromHeight) / STAGE_HEIGHT);
        stageCount = Math.max(MIN_STAGES, Math.min(MAX_STAGES, stageCount));
        stage = 1;
        applyStage();
    }

    private float stageHeight() {
        return stageStartHeight + (stageEndHeight - stageStartHeight) * stage / stageCount;
    }

    /**
     * Neutral points of the current stage (the body is where the stage starts): walking coxa direction,
     * a foothold reachable over the whole stage
     */
    private void applyStage() {
        neutralSpecHeight = stageHeight();
        neutralSpecFrom = pose.z;
        neutralBlend = 1;
        neutralTransition = true;
    }

    /** Walking neutral points for the current height */
    private void setWalkingNeutral() {
        neutralSpecHeight = Float.NaN;
        neutralBlend = 1;
        neutralTransition = false;
    }

    /** A leg's reach stopped the body inside a stage: footholds for where the body is */
    private void restartStageHere() {
        neutralSpecHeight = pose.z;
        neutralSpecFrom = pose.z;
        setStep(1);
    }

    /** Stage step 2 done (at the stage height): next stage, or true if it was the last one */
    private boolean nextStage() {
        if (stage >= stageCount) {
            return true;
        }
        stage++;
        applyStage();
        setStep(1);
        return false;
    }

    /**
     * Posture transitions, step by step:
     * LYING_DOWN  0: wait until the body has stopped, plan stages down to restHeight / sideways
     *             1: every foot steps to the stage's neutral point
     *             2: body to the stage height on the planted feet; next stage -> 1
     *             3: lower restFootLift more (the belly takes the weight)
     *             4: the unloaded feet step out to the rest points -> RESTING
     * STANDING_UP 0: wait until the body has stopped, plan stages up to standHeight (from restHeight when
     *                resting: the first step pulls the hovering feet in before they load)
     *             1, 2: as above
     *             3: at standHeight the feet step to the walking neutral points -> STANDING
     * A stepping step (1, 3, 4) stuck for STEP_TIMEOUT goes on anyway (isSteppingStuck).
     * If a leg's reach stops the body in step 2, the feet step to the neutral points of where the body is
     * (step 1 again) and it continues from there. Lying down ends with blend 0 (sideways) only in step 4,
     * standing up switches to the walking direction in its first (unloaded) step.
     */
    private void updatePosture() {
        postureStepTime += lastDt;
        switch (posture) {
            case LYING_DOWN:
                if (postureStep == 0 && !isMovingCommanded() && heightSpeed == 0 && pose.isLevel()) {
                    startStages(pose.z, restHeight);
                    setStep(1);
                } else if (postureStep == 1 && (areFeetSettled() || isSteppingStuck())) {
                    setStep(2);
                } else if (postureStep == 2) {
                    if (isAtHeight(stageHeight())) {
                        if (nextStage()) {
                            setStep(3);
                        }
                    } else if (heightLimited) {
                        restartStageHere();
                    }
                } else if (postureStep == 3 && isAtHeight(restHeight - restFootLift)) {
                    setRestNeutral();
                    setStep(4);
                } else if (postureStep == 4 && (areFeetSettled() || isSteppingStuck())) {
                    posture = Posture.RESTING;
                }
                break;
            case STANDING_UP:
                if (postureStep == 0 && heightSpeed == 0 && pose.isLevel()) {
                    startStages(Math.max(pose.z, restHeight), standHeight);
                    setStep(1);
                } else if (postureStep == 1 && (areFeetSettled() || isSteppingStuck())) {
                    setStep(2);
                } else if (postureStep == 2) {
                    if (isAtHeight(stageHeight())) {
                        if (nextStage()) {
                            setWalkingNeutral();
                            setStep(3);
                        }
                    } else if (heightLimited) {
                        restartStageHere();
                    }
                } else if (postureStep == 3 && (areFeetSettled() || isSteppingStuck())) {
                    posture = Posture.STANDING;
                    idleTime = 0;
                }
                break;
            case STANDING:
                if (quadWanted != quad) {
                    posture = quadWanted ? Posture.RAISING_LEGS : Posture.LOWERING_LEGS;
                    setStep(0);
                } else if (lieDownPending) {
                    lieDownPending = false;
                    lieDown();
                }
                break;
            case RAISING_LEGS:
                // (0) into the four legs height range on six legs first
                if (postureStep == 0 && isAtHeight(quadEntryHeight()) && isStill()) {
                    quadNeutral = true;
                    setStep(1);
                } else if (postureStep == 1 && (areFeetSettled() || isSteppingStuck())) {
                    setStep(2);
                } else if (postureStep == 2 && raiseNextLeg()) {
                    quad = true;
                    governorCachedLimit = Float.NaN;
                    posture = Posture.STANDING;
                    idleTime = 0;
                }
                break;
            case LOWERING_LEGS:
                if (postureStep == 0 && isStill()) {
                    setStep(1);
                } else if (postureStep == 1 && lowerNextLeg()) {
                    quad = false;
                    governorCachedLimit = Float.NaN;
                    quadNeutral = false;
                    setStep(2);
                } else if (postureStep == 2 && (areFeetSettled() || isSteppingStuck())) {
                    posture = Posture.STANDING;
                    idleTime = 0;
                }
                break;
            default:
                break;
        }
    }

    /** The height the way into the quadruped mode moves the body to: the current one within the range */
    private float quadEntryHeight() {
        return clamp(pose.z, quadMinHeight, Math.min(maxBodyHeight, quadMaxHeight));
    }

    /** The body stopped, level, no leg stepping */
    private boolean isStill() {
        if (isMovingCommanded() || heightSpeed != 0 || !pose.isLevel()) {
            return false;
        }
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.SWING) {
                return false;
            }
        }
        return true;
    }

    /**
     * Raising step 2: the legs of raiseMask go up one after the other, each once the others keep the centre of
     * mass inside their support (the body shifts towards it before). True when all are held up.
     */
    private boolean raiseNextLeg() {
        for (int i = 0; i < legCount; i++) {
            if ((raiseMask & (1 << i)) == 0) {
                continue;
            }
            if (phase[i] == Phase.RAISED) {
                if (raiseDirection[i] != 0) {
                    return false;
                }
                continue;
            }
            if (isStableWithout(i)) {
                startRaise(i, footBody[i], 1);
            } else {
                shiftBodyTowardsSupportWithout(i, lastDt);
            }
            return false;
        }
        return true;
    }

    /**
     * Lowering step 1: the raised legs go down one after the other (the last raised first) to their six legs
     * neutral points - waiting while a neighbour is in the way. True when all are on the ground.
     */
    private boolean lowerNextLeg() {
        for (int i = legCount - 1; i >= 0; i--) {
            if (phase[i] != Phase.RAISED) {
                continue;
            }
            if (raiseDirection[i] != 0) {
                return false;
            }
            neutralPoint(i, nextSwing);
            // down from the raised pose itself (the dance's offsets back to none first: the path starts there)
            if (hasRaisedOffset(i)) {
                return false;
            }
            if (isFootAllowed(i, nextSwing[0], nextSwing[1], nextSwing[2])) {
                startRaise(i, nextSwing, -1);
            }
            return false;
        }
        return true;
    }

    private boolean isAtHeight(float height) {
        return Math.abs(pose.z - height) < HEIGHT_TOLERANCE && heightSpeed == 0;
    }

    /** Every foot on the ground at its neutral point */
    private boolean areFeetSettled() {
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                continue;
            }
            if (phase[i] != Phase.STANCE || neutralOffset(i) > settleTolerance) {
                return false;
            }
        }
        return true;
    }

    private boolean isMovingCommanded() {
        return commandVx != 0 || commandVy != 0 || commandYawRate != 0;
    }

    // ---------------------------------------------------------------- body motion

    private void moveBody(float dt) {
        if (!isMovingCommanded()) {
            speedScale = 1;
            swayHold = false;
            return;
        }
        if (swayHold) {
            speedScale = 0;
            return;
        }
        currentStabilityMargin(); // builds the support polygon used by isFeasible
        float scale = 1;
        if (!isFeasible(stepPose(dt, 1))) {
            // Bisection: lo is always feasible (current pose), hi never is
            float lo = 0, hi = 1;
            for (int i = 0; i < SEARCH_ITERATIONS; i++) {
                float mid = (lo + hi) / 2;
                if (isFeasible(stepPose(dt, mid))) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            scale = lo;
        }
        speedScale = scale;
        if (scale > 0) {
            pose.set(stepPose(dt, scale));
        }
    }

    private void moveHeight(float dz) {
        float top = quad ? Math.min(maxBodyHeight, quadMaxHeight) : maxBodyHeight;
        if (dz > 0 && pose.z + dz > top) {
            dz = Math.max(0, top - pose.z);
        }
        if (quad && dz < 0 && pose.z + dz < quadMinHeight) {
            dz = Math.min(0, quadMinHeight - pose.z);
        }
        currentStabilityMargin(); // builds the support polygon used by isFeasible
        float lo = 0, hi = 1;
        candidate.set(pose);
        candidate.z = Math.max(MIN_BODY_HEIGHT, pose.z + dz);
        if (!isFeasible(candidate)) {
            heightLimited = true;
            for (int i = 0; i < SEARCH_ITERATIONS; i++) {
                float mid = (lo + hi) / 2;
                candidate.set(pose);
                candidate.z = Math.max(MIN_BODY_HEIGHT, pose.z + dz * mid);
                if (isFeasible(candidate)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            candidate.set(pose);
            candidate.z = Math.max(MIN_BODY_HEIGHT, pose.z + dz * lo);
        }
        pose.z = candidate.z;
    }

    /**
     * Pose after moving for dt with the commanded velocity scaled by scale, written to the shared candidate
     */
    private BodyPose stepPose(float dt, float scale) {
        float cos = (float) Math.cos(pose.yaw);
        float sin = (float) Math.sin(pose.yaw);
        float dx = commandVx * scale * dt;
        float dy = commandVy * scale * dt;
        float turn = commandYawRate * scale * dt;
        if (Math.abs(turn) > ARC_MIN_TURN) {
            // constant velocity in the body frame while it turns: an arc (the look-ahead of timeToLimit
            // goes up to a second - a straight line would miss the end point by centimetres)
            float sinTurn = (float) Math.sin(turn) / turn;
            float versTurn = (1 - (float) Math.cos(turn)) / turn;
            float ax = dx * sinTurn - dy * versTurn;
            float ay = dx * versTurn + dy * sinTurn;
            dx = ax;
            dy = ay;
        }
        return candidate.set(
                pose.x + dx * cos - dy * sin,
                pose.y + dx * sin + dy * cos,
                pose.z,
                pose.yaw + turn,
                pose.roll,
                pose.pitch);
    }

    /**
     * Stance feet and landing points of swing legs must stay reachable (swing feet move with the body,
     * only a height change moves their landing point) and neighbouring legs must keep their clearance - or at least not get any closer if they already
     * are too close.
     */
    private boolean isFeasible(BodyPose candidatePose) {
        candidateTilt.set(candidatePose.roll, candidatePose.pitch);
        reachTilt = candidateTilt;
        boolean feasible = isFeasibleTilted(candidatePose);
        reachTilt = poseTilt;
        return feasible;
    }

    /** isFeasible with reachTilt set to the candidate's tilt */
    private boolean isFeasibleTilted(BodyPose candidatePose) {
        infeasibleLeg = -1;
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                continue;   // its joints don't follow the body
            }
            if (phase[i] != Phase.STANCE) {
                candidateFoot[i][0] = footBody[i][0];
                candidateFoot[i][1] = footBody[i][1];
                candidateFoot[i][2] = footBody[i][2];
                // The landing point is on the floor - a height change moves it in the body frame
                Frames.bodyToLeg(legs[i], swingTarget[i][0], swingTarget[i][1], -candidatePose.z, point);
                if (!isReachableInLeg(i, point[0], point[1], point[2])) {
                    return false;
                }
                // a tilt turns the body under the swing foot (it stays put in the level frame): the foot and the
                // swing's start (its joint space fallback, see swingPosition) must stay reachable
                if (candidateTilt.roll != poseTilt.roll || candidateTilt.pitch != poseTilt.pitch) {
                    if (!isReachableInBody(i, footBody[i][0], footBody[i][1], footBody[i][2])
                            || !isReachableInBody(i, swingStart[i][0], swingStart[i][1], swingStart[i][2])) {
                        return false;
                    }
                }
                continue;
            }
            float[] foot = footWorld[i];
            Frames.worldToLevel(candidatePose, foot[0], foot[1], foot[2], candidateFoot[i]);
            float[] bodyFoot = candidateFoot[i];
            if (!candidateTilt.level) {
                // through the body frame - as legDistance below does (the firmware reuses this IK there)
                Tilt t = candidateTilt;
                Frames.levelToBody(t.cr, t.sr, t.cp, t.sp, bodyFoot[0], bodyFoot[1], bodyFoot[2], bodyI);
                bodyFoot = bodyI;
            }
            Frames.bodyToLeg(legs[i], bodyFoot[0], bodyFoot[1], bodyFoot[2], point);
            if (!isReachableInRealLeg(i, point[0], point[1], point[2])) {
                return infeasibleAt(i);
            }
            // the joints of a stance leg follow the body - no faster than the servos can (angles: from the IK above)
            if (maxJointSpeed > 0 && lastDt > 0) {
                float step = maxJointSpeed * lastDt;
                if (Math.abs(angles.coxa - jointNow[i][0]) > step || Math.abs(angles.femur - jointNow[i][1]) > step
                        || Math.abs(angles.tibia - jointNow[i][2]) > step) {
                    return infeasibleAt(i);
                }
            }
            // the knee no straighter than minStanceKnee (angles: still from the IK above)
            if (angles.tibia < minStanceKnee && angles.tibia < jointNow[i][2]) {
                return infeasibleAt(i);
            }
            // (after the joint checks: neutralPoint may recompute and overwrite `angles`)
            // the body waits for a leg that can't step instead of dragging it to the edge of its reach
            neutralPoint(i, point2);
            float ax = candidateFoot[i][0] - point2[0], ay = candidateFoot[i][1] - point2[1];
            float after = ax * ax + ay * ay;
            float stanceLimit = comfortRadius + STANCE_OFFSET_MARGIN;
            if (after > stanceLimit * stanceLimit) {
                float bx = footBody[i][0] - point2[0], by = footBody[i][1] - point2[1];
                if (after > bx * bx + by * by) {
                    return infeasibleAt(i);
                }
            }
        }
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                continue;
            }
            int j = next(i);
            float after = legDistance(i, candidateFoot[i], j, candidateFoot[j], candidateTilt);
            if (after < legClearance && after < legDistance(i, footBody[i], j, footBody[j], poseTilt) - EPSILON) {
                return false;
            }
        }
        // Lift-off decisions predict where the body goes; if the command changes mid-swing the
        // prediction is wrong - never let the body move closer to tipping over than this
        float floor = requiredMargin() / 2;
        float before = polygon.margin(pose.x, pose.y);
        float after = polygon.margin(candidatePose.x, candidatePose.y);
        return after >= floor || after >= before - EPSILON;
    }

    private boolean infeasibleAt(int i) {
        infeasibleLeg = i;
        return false;
    }

    /** Top view distance between legs i and j, feet in the level body frame, the body tilted by t */
    private float legDistance(int i, float[] footI, int j, float[] footJ, Tilt t) {
        return legDistance(i, footI[0], footI[1], footI[2], j, footJ[0], footJ[1], footJ[2], t);
    }

    private float legDistance(int i, float x, float y, float z, int j, float xj, float yj, float zj, Tilt t) {
        if (t.level) {
            return clearance.distance(legs[i], x, y, z, legs[j], xj, yj, zj);
        }
        // the legs hit each other in the body frame
        Frames.levelToBody(t.cr, t.sr, t.cp, t.sp, x, y, z, tilted);
        Frames.levelToBody(t.cr, t.sr, t.cp, t.sp, xj, yj, zj, tiltedJ);
        return clearance.distance(legs[i], tilted[0], tilted[1], tilted[2], legs[j], tiltedJ[0], tiltedJ[1], tiltedJ[2]);
    }

    /**
     * Whether leg i may put its foot at (x, y, z) in the body frame: reachable and clear of both
     * neighbours at their current positions
     */
    private boolean isFootAllowedBy(int i, float x, float y, float z, boolean neighbours) {
        if (neighbours) {
            return isFootAllowed(i, x, y, z);
        }
        return isReachableInBody(i, x, y, z) && angles.tibia >= minStanceKnee;
    }

    private boolean isFootAllowed(int i, float x, float y, float z) {
        // a foothold: where the knee would be straighter than minStanceKnee the leg would be due at once
        if (!isReachableInBody(i, x, y, z) || angles.tibia < minStanceKnee) {
            return false;
        }
        int next = next(i);
        int previous = previous(i);
        return isClearOf(i, x, y, z, next, footBody[next]) && isClearOf(i, x, y, z, previous, footBody[previous]);
    }

    /**
     * Legs are numbered around the body: the neighbours of leg i are the next legs either way that are not RAISED
     * (out of the gait) - i + 1 and i - 1 on six legs
     */
    private int next(int i) {
        int j = (i + 1) % legCount;
        while (phase[j] == Phase.RAISED && j != i) {
            j = (j + 1) % legCount;
        }
        return j;
    }

    private int previous(int i) {
        int j = (i + legCount - 1) % legCount;
        while (phase[j] == Phase.RAISED && j != i) {
            j = (j + legCount - 1) % legCount;
        }
        return j;
    }

    private int neighbour(int i, int k) {
        return k > 0 ? next(i) : previous(i);
    }

    private boolean isClearOf(int i, float x, float y, float z, int j, float[] footJ) {
        return legDistance(i, x, y, z, j, footJ[0], footJ[1], footJ[2], reachTilt) >= legClearance;
    }

    // ---------------------------------------------------------------- swing

    private void advanceSwings(float dt) {
        float ground = -pose.z;
        for (int i = 0; i < legCount; i++) {
            if (phase[i] != Phase.SWING) {
                continue;
            }
            float previous = swingProgress[i];
            swingProgress[i] += dt / swingTime[i];
            // A neighbour may have moved into the path (the command changed since lift-off):
            // wait in the air rather than hit it
            swingPosition(i, nextSwing);
            if (!swingDown[i] && wouldGetCloser(i, nextSwing)) {
                swingProgress[i] = previous;
                if (++swingHeldTicks[i] >= SWING_HOLD_REPLAN_TICKS) {
                    replanSwing(i);
                }
                continue;
            }
            swingHeldTicks[i] = 0;
            if (swingProgress[i] >= 1) {
                Frames.levelToWorld(pose, swingTarget[i][0], swingTarget[i][1], ground, footWorld[i]);
                footWorld[i][2] = 0;
                phase[i] = Phase.STANCE;
            }
        }
    }

    /**
     * The neighbour in the way is on the ground and the body won't push it closer, so waiting would
     * never end - start a new swing from where the foot is now, to a foothold clear of the neighbours
     */
    private void replanSwing(int i) {
        // not predicting the neighbours: they are stuck too (the body waits for this leg to land)
        if (!chooseFoothold(i, nextSwing, false)) {
            putDown(i);
            return;
        }
        swingDown[i] = false;
        swingStart[i][0] = footBody[i][0];
        swingStart[i][1] = footBody[i][1];
        swingStart[i][2] = footBody[i][2];
        swingTarget[i][0] = nextSwing[0];
        swingTarget[i][1] = nextSwing[1];
        swingTarget[i][2] = nextSwing[2];
        swingProgress[i] = 0;
        swingTime[i] = swingTimeFor(i, swingMinTime[i]);
        swingHeldTicks[i] = 0;
    }

    /**
     * No clear foothold for a held swing: put the foot straight down where it is - seen from above it does not
     * move, so it gets no closer to the neighbour (the knee may shift a little: not checked). Otherwise the leg
     * could hang in the air for good while the others wait for it (seen with slower, joint speed limited swings).
     */
    private void putDown(int i) {
        if (!isReachableInBody(i, footBody[i][0], footBody[i][1], -pose.z)) {
            return;
        }
        swingStart[i][0] = footBody[i][0];
        swingStart[i][1] = footBody[i][1];
        swingStart[i][2] = footBody[i][2];
        swingTarget[i][0] = footBody[i][0];
        swingTarget[i][1] = footBody[i][1];
        swingTarget[i][2] = -pose.z;
        swingLift[i] = 0;
        swingProgress[i] = 0;
        swingTime[i] = swingTimeFor(i, swingMinTime[i]);
        swingHeldTicks[i] = 0;
        swingDown[i] = true;
    }

    private boolean wouldGetCloser(int i, float[] next) {
        for (int k = -1; k <= 1; k += 2) {
            int j = neighbour(i, k);
            float after = legDistance(i, next, j, footBody[j], poseTilt);
            if (after < legClearance && after < legDistance(i, footBody[i], j, footBody[j], poseTilt) - EPSILON) {
                return true;
            }
        }
        return false;
    }

    /**
     * Swing foot position in the body frame. The horizontal move is interpolated in the leg's polar
     * coordinates (coxa angle and distance from the coxa axis): the reachable area is an annular
     * sector around the coxa, and a straight line between two of its points can cut through the hole
     * in the middle, an arc around the coxa can not. Smooth start/stop, lift highest at 42 % (LIFT_SHAPE).
     * Near the edge of reach the servos may not allow the full lift - the foot is then raised as high
     * as they do allow at that point.
     */
    private void swingPosition(int i, float[] out) {
        float t = Math.min(1, swingProgress[i]);
        float s = t * t * (3 - 2 * t);
        LegMount mount = legs[i];
        float ground = -pose.z - mount.z;

        Frames.bodyToLeg(mount, swingStart[i][0], swingStart[i][1], swingStart[i][2], point);
        float startAngle = (float) Math.atan2(point[1], point[0]);
        float startRadius = (float) Math.sqrt(point[0] * point[0] + point[1] * point[1]);
        float startZ = point[2];
        Frames.bodyToLeg(mount, swingTarget[i][0], swingTarget[i][1], swingTarget[i][2], point);
        float targetAngle = (float) Math.atan2(point[1], point[0]);
        float targetRadius = (float) Math.sqrt(point[0] * point[0] + point[1] * point[1]);

        float angle = startAngle + (targetAngle - startAngle) * s;
        float radius = startRadius + (targetRadius - startRadius) * s;
        float x = radius * (float) Math.cos(angle);
        float y = radius * (float) Math.sin(angle);
        float base = startZ + (ground - startZ) * s;

        float lift = swingLift[i] * LIFT_SHAPE * t * (1 - t) * (2 - t);
        if (lift > 0 && !isReachableInLeg(i, x, y, base + lift)) {
            float lo = 0, hi = lift;
            for (int k = 0; k < SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                if (isReachableInLeg(i, x, y, base + mid)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            lift = lo;
        }
        if (!isReachableInLeg(i, x, y, base + lift)) {
            // Close to the body the reachable area is curved and even the arc can leave it.
            // Servo limits are a box in joint space, so interpolating joint angles always stays
            // within them - follow that path, as close to the desired point as reachable.
            desired[0] = x;
            desired[1] = y;
            desired[2] = base + lift;
            jointSpaceSwingPosition(i, s, point);
            float lo = 0, hi = 1;
            for (int k = 0; k < SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                if (isReachableInLeg(i, point[0] + (desired[0] - point[0]) * mid,
                        point[1] + (desired[1] - point[1]) * mid,
                        point[2] + (desired[2] - point[2]) * mid)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            x = point[0] + (desired[0] - point[0]) * lo;
            y = point[1] + (desired[1] - point[1]) * lo;
            float z = point[2] + (desired[2] - point[2]) * lo;
            Frames.legToBody(mount, x, y, z, out);
            return;
        }
        Frames.legToBody(mount, x, y, base + lift, out);
    }

    /**
     * Foot position (level leg frame) after interpolating joint angles from the lift-off point to the landing point
     */
    private void jointSpaceSwingPosition(int i, float s, float[] out) {
        LegMount mount = legs[i];
        Frames.bodyToLeg(mount, swingStart[i][0], swingStart[i][1], swingStart[i][2], out);
        levelLegToLeg(i, out[0], out[1], out[2], out, reachTilt);
        kinematics.inverse(out[0], out[1], out[2], startAngles);
        Frames.bodyToLeg(mount, swingTarget[i][0], swingTarget[i][1], -pose.z, out);
        levelLegToLeg(i, out[0], out[1], out[2], out, reachTilt);
        kinematics.inverse(out[0], out[1], out[2], targetAngles);
        angles.set(
                startAngles.coxa + (targetAngles.coxa - startAngles.coxa) * s,
                startAngles.femur + (targetAngles.femur - startAngles.femur) * s,
                startAngles.tibia + (targetAngles.tibia - startAngles.tibia) * s);
        kinematics.forward(angles, out);
        legToLevelLeg(i, out[0], out[1], out[2], out, reachTilt);
    }

    // ---------------------------------------------------------------- raised legs

    /**
     * Leg i out of the gait: direction 1 raises it from `ground` (its foot, level body frame), -1 lowers it from the
     * raised pose to `ground` (a foothold). The path: straight up / down between `ground` and raiseLift above it
     * (as high as the servos allow), the joints turning between there and the raised pose (stays within the
     * servo limits: both ends are within them).
     */
    private void startRaise(int i, float[] ground, int direction) {
        float x = ground[0], y = ground[1], z = -pose.z;
        float lift = raiseLift;
        if (!isReachableInBody(i, x, y, z + lift)) {
            float lo = 0, hi = lift;
            for (int k = 0; k < SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                if (isReachableInBody(i, x, y, z + mid)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            lift = lo;
        }
        raiseGround[i][0] = x;
        raiseGround[i][1] = y;
        raiseGround[i][2] = z;
        raiseLifted[i][0] = x;
        raiseLifted[i][1] = y;
        raiseLifted[i][2] = z + lift;
        Frames.bodyToLeg(legs[i], x, y, z + lift, point);
        levelLegToLeg(i, point[0], point[1], point[2], point, poseTilt);
        kinematics.inverse(point[0], point[1], point[2], angles);
        raiseFrom[i][0] = angles.coxa;
        raiseFrom[i][1] = angles.femur;
        raiseFrom[i][2] = angles.tibia;
        raiseProgress[i] = direction > 0 ? 0 : 1;
        raiseDirection[i] = direction;
        phase[i] = Phase.RAISED;
    }

    /** Raising / lowering legs move on; a lowered leg lands (STANCE) */
    private void advanceRaised(float dt) {
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED && raiseDirection[i] == 0) {
                // held up: the dance's joint offsets, rate limited; back to none outside the four legs stance
                boolean dancing = quad && posture == Posture.STANDING;
                for (int j = 0; j < 3; j++) {
                    raisedOffset[i][j] = approach(raisedOffset[i][j], dancing ? raisedOffsetWanted[i][j] : 0,
                            raisedOffsetSpeed * dt);
                }
            }
            if (phase[i] != Phase.RAISED || raiseDirection[i] == 0) {
                continue;
            }
            raiseProgress[i] += raiseDirection[i] * dt / raiseDuration;
            if (raiseProgress[i] >= 1) {
                raiseProgress[i] = 1;
                raiseDirection[i] = 0;
            } else if (raiseProgress[i] <= 0) {
                raiseProgress[i] = 0;
                raiseDirection[i] = 0;
                Frames.levelToWorld(pose, raiseGround[i][0], raiseGround[i][1], raiseGround[i][2], footWorld[i]);
                footWorld[i][2] = 0;
                phase[i] = Phase.STANCE;
            }
        }
    }

    private boolean hasRaisedOffset(int i) {
        return raisedOffset[i][0] != 0 || raisedOffset[i][1] != 0 || raisedOffset[i][2] != 0;
    }

    /**
     * Dance: the body height moves towards its base + heightBobWanted at heightBobSpeed, as far as feasible - only
     * standing still (otherwise back to the base). The neutral points stay those of the base height (no stepping).
     */
    private void moveHeightBob(float dt) {
        float wanted = posture == Posture.STANDING && !isMovingCommanded() ? heightBobWanted : 0;
        float step = approach(heightBob, wanted, heightBobSpeed * dt) - heightBob;
        float before = pose.z;
        moveHeight(step);
        heightBob += pose.z - before;
        if (Math.abs(heightBob) < EPSILON && wanted == 0) {
            heightBob = 0;
        }
    }

    /**
     * Dance: turn the joints of raised leg i from the raised pose (rad: coxa counter-clockwise, femur down, tibia
     * bent more) - followed at raisedOffsetSpeed, within the servo travel, only while standing on four legs
     */
    public void setRaisedOffset(int i, float coxa, float femur, float tibia) {
        raisedOffsetWanted[i][0] = coxa;
        raisedOffsetWanted[i][1] = femur;
        raisedOffsetWanted[i][2] = tibia;
    }

    /** Dance: the body this far above (+) / below its height, mm - followed standing still, as far as reachable */
    public void setHeightBob(float dz) {
        heightBobWanted = dz;
    }

    public float getHeightBob() {
        return heightBob;
    }

    /** The raised pose of leg i (planner joint angles), within the servo limits */
    private void raisedAngles(int i, JointAngles out) {
        LegMount mount = legs[i];
        float side = mount.x < 0 ? -1 : 1;   // turning towards the front: clockwise on the left, seen from above
        float half = RobotGeometry.SERVO_RANGE / 2 - SERVO_MARGIN;
        float[] offset = raisedOffset[i];
        out.set(clamp(mount.coxaCenter + side * raisedCoxaTurn + offset[0], mount.coxaCenter - half, mount.coxaCenter + half),
                clamp(-raisedFemur + offset[1], -half, half),
                clamp(raisedTibia + offset[2], RobotGeometry.TIBIA_ANGLE_OFFSET - half, RobotGeometry.TIBIA_ANGLE_OFFSET + half));
    }

    private static float clamp(float value, float min, float max) {
        return Math.max(min, Math.min(max, value));
    }

    /** RAISED leg i: its foot in its real frame (footLeg) and in the level body frame (footBody) */
    private void raisedFoot(int i) {
        float p = raiseProgress[i];
        if (p < RAISE_LIFT_SHARE) {
            float t = p / RAISE_LIFT_SHARE;
            float s = t * t * (3 - 2 * t);
            for (int k = 0; k < 3; k++) {
                footBody[i][k] = raiseGround[i][k] + (raiseLifted[i][k] - raiseGround[i][k]) * s;
            }
            Frames.bodyToLeg(legs[i], footBody[i][0], footBody[i][1], footBody[i][2], footLeg[i]);
            levelLegToLeg(i, footLeg[i][0], footLeg[i][1], footLeg[i][2], footLeg[i], poseTilt);
            return;
        }
        float t = (p - RAISE_LIFT_SHARE) / (1 - RAISE_LIFT_SHARE);
        float s = t * t * (3 - 2 * t);
        raisedAngles(i, targetAngles);
        angles.set(raiseFrom[i][0] + (targetAngles.coxa - raiseFrom[i][0]) * s,
                raiseFrom[i][1] + (targetAngles.femur - raiseFrom[i][1]) * s,
                raiseFrom[i][2] + (targetAngles.tibia - raiseFrom[i][2]) * s);
        kinematics.forward(angles, footLeg[i]);
        legToLevelLeg(i, footLeg[i][0], footLeg[i][1], footLeg[i][2], point, poseTilt);
        Frames.legToBody(legs[i], point[0], point[1], point[2], footBody[i]);
    }

    private void liftLegs(float dt) {
        if (hasRaisedLegs()) {
            liftLegsOnFour(dt);
            return;
        }
        int blockedByStability = -1;
        int stanceCount = 0;
        for (int i = 0; i < legCount; i++) {
            considered[i] = phase[i] != Phase.STANCE;
            waiting[i] = false;
            if (phase[i] == Phase.STANCE) {
                stanceCount++;
                urgency[i] = i == tiltBlockingLeg ? 0 : timeToLimit(i);
            }
        }
        // Most urgent first; at most one pass over the legs
        while (stanceCount > 3) {
            int best = -1;
            for (int i = 0; i < legCount; i++) {
                if (!considered[i] && (best < 0 || urgency[i] < urgency[best])) {
                    best = i;
                }
            }
            if (best < 0) {
                break;
            }
            considered[best] = true;
            if (urgency[best] > liftAheadFor(best)) {
                continue; // a less urgent leg with slower steps may still be due
            }
            if (hasSwingingNeighbour(best)) {
                waiting[best] = true;
                continue;
            }
            // A less urgent leg must not take the turn of a waiting neighbour: when the step is shorter
            // than liftAheadTime (fast walking) a leg is due again as soon as it lands, and lifting it
            // again would keep its neighbour waiting forever (seen: one tripod stepping on the spot)
            if (hasWaitingNeighbour(best)) {
                continue;
            }
            if (!isStableWithout(best)) {
                if (blockedByStability < 0) {
                    blockedByStability = best;
                }
                continue;
            }
            if (lift(best)) {
                stanceCount--;
            }
        }
        if (blockedByStability >= 0 && phase[blockedByStability] == Phase.STANCE) {
            shiftBodyTowardsSupportWithout(blockedByStability, dt);
        }
    }

    /** The stability margin in force: quadStabilityMargin with legs raised, else minStabilityMargin, mm */
    private float requiredMargin() {
        return hasRaisedLegs() ? quadStabilityMargin : minStabilityMargin;
    }

    private boolean hasRaisedLegs() {
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                return true;
            }
        }
        return false;
    }

    /**
     * Move the body towards the centre of the feet that would remain on the ground, so that leg
     * `lifted` can be lifted safely - what animals do before lifting a leg
     */
    private void shiftBodyTowardsSupportWithout(int lifted, float dt) {
        if (hasRaisedLegs()) {
            swayFor(lifted, dt);
            return;
        }
        float cx = 0, cy = 0;
        int n = 0;
        for (int i = 0; i < legCount; i++) {
            if (i != lifted && phase[i] == Phase.STANCE) {
                cx += footWorld[i][0];
                cy += footWorld[i][1];
                n++;
            }
        }
        if (n < 3) {
            return;
        }
        shiftBody(cx / n - pose.x, cy / n - pose.y, dt);
    }

    /**
     * liftLegs on four legs: the crawl - one leg in the air at a time, in a fixed order (crawlOrder): a hind leg, the
     * fore leg on its side, the other hind leg, the other fore leg (hind / fore along the motion). Every lift needs the
     * body shifted first (the other three's triangle has the middle on its edge); the order makes each shift short (a
     * hind leg put forward moves its fore leg's triangle forward). Choosing the leg freely (urgency, slack, cost) kept
     * swinging the body between legs or stepping one leg on the spot. The body shifts for the next leg at once; once
     * the leg is due (or the body is blocked) the body waits for the shift, and the leg steps when stable.
     */
    private void liftLegsOnFour(float dt) {
        // the body could not follow the command (not waiting for a shift: speedScale is 0 then)
        boolean blocked = !swayHold && speedScale <= BLOCKED_SCALE;
        swayHold = false;
        int next = crawlNext();
        swayLeg = next;
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.SWING) {
                // While a leg is in the air the body does not run past the edge of the next leg's triangle (its
                // landing point counts): it would have to come back before that leg (user, 2026-10-22: "a strange
                // little step back after every second step" - the middle legs, ~13 mm). It stops instead.
                if (next >= 0 && swayNeed(next) > -SWAY_EXTRA && isAgainstMotion(swayX, swayY)) {
                    swayHold = true;
                }
                return;
            }
        }
        if (next < 0) {
            return;
        }
        boolean due = blocked;
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.STANCE) {
                urgency[i] = i == tiltBlockingLeg ? 0 : timeToLimit(i);
                due |= i == next ? urgency[i] <= liftAheadFor(i) : urgency[i] <= 0;
            }
        }
        if (!isStableWithout(next)) {
            if (!swayFor(next, dt) && due) {
                // the shift is not possible (a leg out of its reach that way): the next leg in the order goes first
                crawlLast = next;
            }
            // a due leg: the body waits for the shift (walking it often runs away from the triangle faster)
            swayHold = due;
        } else if (due && lift(next)) {
            crawlLast = next;
        }
    }

    /**
     * The next leg of the crawl: the order hind A, fore A, hind B, fore B goes on from the last leg that stepped
     * (crawlLast). Hind / fore: the two feet behind / ahead along the body's motion (their neutral points), A / B: the
     * two sides of it. Turning in place: around the body against the turn. -1: no motion or fewer than four legs.
     */
    private int crawlNext() {
        int count = 0;
        for (int i = 0; i < legCount; i++) {
            if (phase[i] != Phase.RAISED) {
                crawlLegs[count++] = i;
            }
        }
        if (count != 4) {
            return -1;
        }
        float mx = commandVx, my = commandVy;
        float speed = (float) Math.sqrt(mx * mx + my * my);
        if (speed < CRAWL_MIN_SPEED) {
            if (commandYawRate == 0) {
                return -1;
            }
            // turning in place: around the body (the legs' order around it), against the turn
            int last = indexIn(crawlLegs, crawlLast);
            if (last < 0) {
                return crawlLegs[0];
            }
            return crawlLegs[(last + (commandYawRate > 0 ? 3 : 1)) % 4];
        }
        mx /= speed;
        my /= speed;
        // sort by the neutral point along the motion: [0], [1] hind, [2], [3] fore
        for (int k = 0; k < 4; k++) {
            neutralPoint(crawlLegs[k], point2);
            crawlKey[k] = point2[0] * mx + point2[1] * my;
            crawlSide[k] = mx * point2[1] - my * point2[0];
        }
        for (int a = 1; a < 4; a++) {
            for (int b = a; b > 0 && crawlKey[b] < crawlKey[b - 1]; b--) {
                swap(b, b - 1);
            }
        }
        // the sequence: hind A, the fore leg on its side, hind B, the other fore leg
        boolean sameSide = crawlSide[0] * crawlSide[2] > 0;
        crawlOrder[0] = crawlLegs[0];
        // walking diagonally (within 22.5 deg of 45 deg): the diagonal order - hind A, the fore leg on the other side
        boolean diagonal = Math.abs(2 * mx * my) > DIAGONAL_SIN;
        boolean firstFore2 = sameSide != diagonal;
        crawlOrder[1] = firstFore2 ? crawlLegs[2] : crawlLegs[3];
        crawlOrder[2] = crawlLegs[1];
        crawlOrder[3] = firstFore2 ? crawlLegs[3] : crawlLegs[2];
        int last = indexIn(crawlOrder, crawlLast);
        if (last < 0) {
            // start with the hind leg further behind its neutral point
            return behindNeutral(crawlOrder[0]) >= behindNeutral(crawlOrder[2]) ? crawlOrder[0] : crawlOrder[2];
        }
        return crawlOrder[(last + 1) % 4];
    }

    private void swap(int a, int b) {
        int leg = crawlLegs[a];
        crawlLegs[a] = crawlLegs[b];
        crawlLegs[b] = leg;
        float key = crawlKey[a];
        crawlKey[a] = crawlKey[b];
        crawlKey[b] = key;
        float side = crawlSide[a];
        crawlSide[a] = crawlSide[b];
        crawlSide[b] = side;
    }

    private static int indexIn(int[] legs, int leg) {
        for (int k = 0; k < legs.length; k++) {
            if (legs[k] == leg) {
                return k;
            }
        }
        return -1;
    }

    /** Whether the direction (world frame) is against the commanded motion of the body */
    private boolean isAgainstMotion(float dx, float dy) {
        float cos = (float) Math.cos(pose.yaw), sin = (float) Math.sin(pose.yaw);
        return dx * (commandVx * cos - commandVy * sin) + dy * (commandVx * sin + commandVy * cos) < 0;
    }

    /**
     * On four legs: the leg the crawl lifts next (-1: none, not on four legs) - its support triangle is the other
     * three feet (a leg in the air: where it lands). For the simulator's floor overlay.
     */
    public int getCrawlNext() {
        return hasRaisedLegs() && swayLeg >= 0 && phase[swayLeg] != Phase.RAISED ? swayLeg : -1;
    }

    /** How far behind its neutral point the foot of stance leg i is along the foot's motion, mm */
    private float behindNeutral(int i) {
        neutralPoint(i, point2);
        float ux = footVelocityX(point2[0], point2[1]);
        float uy = footVelocityY(point2[0], point2[1]);
        float speed = (float) Math.sqrt(ux * ux + uy * uy);
        return speed < EPSILON ? 0 : ((footBody[i][0] - point2[0]) * ux + (footBody[i][1] - point2[1]) * uy) / speed;
    }

    /**
     * On four legs: how far the body must shift before leg `lifted` can be lifted (<= 0: none) - the centre of mass,
     * now and where the command takes it by the end of a swing (isStableWithout checks there too), SWAY_EXTRA more
     * than minStabilityMargin inside the other three's triangle. swayX / swayY: the direction (world frame), away
     * from the triangle's edge closest to it.
     */
    private float swayNeed(int lifted) {
        polygon.clear();
        for (int i = 0; i < legCount; i++) {
            if (i != lifted && phase[i] == Phase.STANCE) {
                polygon.add(footWorld[i][0], footWorld[i][1]);
            } else if (i != lifted && phase[i] == Phase.SWING) {
                // where it lands
                Frames.levelToWorld(pose, swingTarget[i][0], swingTarget[i][1], 0, point2);
                polygon.add(point2[0], point2[1]);
            }
        }
        polygon.build();
        int hull = polygon.getHullSize();
        if (hull < 3) {
            return Float.POSITIVE_INFINITY;
        }
        float cos = (float) Math.cos(pose.yaw), sin = (float) Math.sin(pose.yaw);
        float qx = pose.x + (commandVx * cos - commandVy * sin) * swingDuration;
        float qy = pose.y + (commandVx * sin + commandVy * cos) * swingDuration;
        float worst = Float.POSITIVE_INFINITY;
        for (int e = 0; e < hull; e++) {
            float ax = polygon.getHullX(e), ay = polygon.getHullY(e);
            float ex = polygon.getHullX((e + 1) % hull) - ax, ey = polygon.getHullY((e + 1) % hull) - ay;
            float length = (float) Math.sqrt(ex * ex + ey * ey);
            if (length == 0) {
                continue;
            }
            // counter-clockwise hull: inside on the left, the inward normal (-ey, ex)
            float distance = Math.min((ex * (pose.y - ay) - ey * (pose.x - ax)) / length,
                    (ex * (qy - ay) - ey * (qx - ax)) / length);
            if (distance < worst) {
                worst = distance;
                swayX = -ey / length;
                swayY = ex / length;
            }
        }
        return requiredMargin() + SWAY_EXTRA - worst;
    }

    /**
     * On four legs: shift the body as little as it takes to lift leg `lifted` (swayNeed) - towards the middle of the
     * triangle it was ~45 mm, and every shift costs the legs reach (walking stalled)
     */
    private boolean swayFor(int lifted, float dt) {
        float need = swayNeed(lifted);
        if (need > 0 && need < Float.POSITIVE_INFINITY) {
            return shiftBody(swayX * need, swayY * need, dt);
        }
        return true;
    }

    /**
     * Move the body by (dx, dy) (world frame) at BODY_SHIFT_SPEED (on four legs quadShiftSpeed), as far as feasible
     *
     * @return false if it could not move at all (infeasibleLeg: the leg in the way, if any)
     */
    private boolean shiftBody(float dx, float dy, float dt) {
        float distance = (float) Math.sqrt(dx * dx + dy * dy);
        if (distance < EPSILON) {
            return true;
        }
        float step = Math.min(distance, (hasRaisedLegs() ? quadShiftSpeed : BODY_SHIFT_SPEED) * dt);
        dx *= step / distance;
        dy *= step / distance;
        currentStabilityMargin(); // support polygon for isFeasible
        float lo = 0, hi = 1;
        candidate.set(pose.x + dx, pose.y + dy, pose.z, pose.yaw, pose.roll, pose.pitch);
        if (!isFeasible(candidate)) {
            for (int k = 0; k < SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                candidate.set(pose.x + dx * mid, pose.y + dy * mid, pose.z, pose.yaw, pose.roll, pose.pitch);
                if (isFeasible(candidate)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
        } else {
            lo = 1;
        }
        pose.x += dx * lo;
        pose.y += dy * lo;
        // in the level body frame
        float cos = (float) Math.cos(pose.yaw), sin = (float) Math.sin(pose.yaw);
        bodyShiftX += (dx * cos + dy * sin) * lo;
        bodyShiftY += (-dx * sin + dy * cos) * lo;
        return lo > 0;
    }

    private boolean hasSwingingNeighbour(int i) {
        return phase[next(i)] == Phase.SWING || phase[previous(i)] == Phase.SWING;
    }

    private boolean hasWaitingNeighbour(int i) {
        return waiting[next(i)] || waiting[previous(i)];
    }

    private boolean lift(int i) {
        rememberLiftOffset(i);
        // the body waits (blocked): the neighbours won't move as the command says - don't predict them
        if (!chooseFoothold(i, swingTarget[i], speedScale > BLOCKED_SCALE)) {
            return false;
        }
        startSwing(i, swingDuration, stepHeight);
        walkSwingTime[i] = swingTime[i];
        return true;
    }

    /** liftBehind[i]: how far behind its neutral point the foot of leg i is, along the foot's motion */
    private void rememberLiftOffset(int i) {
        neutralPoint(i, point2);
        float ux = footVelocityX(point2[0], point2[1]);
        float uy = footVelocityY(point2[0], point2[1]);
        float speed = (float) Math.sqrt(ux * ux + uy * uy);
        liftBehind[i] = speed < EPSILON ? 0
                : ((footBody[i][0] - point2[0]) * ux + (footBody[i][1] - point2[1]) * uy) / speed;
    }

    /**
     * liftAheadTime is for swingDuration steps: a leg may wait for a neighbour's whole swing, then needs its
     * own. Legs whose steps take longer (the joint speed limit: high steps, a high body) look ahead as much
     * longer - from their last walking step.
     */
    private float liftAheadFor(int i) {
        return (hasRaisedLegs() ? quadLiftAheadTime : liftAheadTime) * Math.max(1, walkSwingTime[i] / swingDuration);
    }

    /** Leg i into the air towards swingTarget[i] */
    private void startSwing(int i, float duration, float height) {
        swingDown[i] = false;
        swingStart[i][0] = footBody[i][0];
        swingStart[i][1] = footBody[i][1];
        swingStart[i][2] = footBody[i][2];
        swingProgress[i] = 0;
        swingLift[i] = height;
        swingMinTime[i] = duration;
        swingTime[i] = swingTimeFor(i, duration);
        swingHeldTicks[i] = 0;
        phase[i] = Phase.SWING;
    }

    /**
     * How long the swing of leg i (swingStart -> swingTarget, lift swingLift) must take so that no joint
     * turns faster than maxJointSpeed, at least minTime. From the joint moves of the whole step and of the
     * lift alone, times the peak / average speed of their profiles (the lift is fastest right after
     * lift-off, the move in the middle) - 3 IK calls instead of sampling the path.
     */
    private float swingTimeFor(int i, float minTime) {
        return stepTimeFor(i, swingStart[i], swingTarget[i], swingLift[i], minTime);
    }

    /**
     * How long a step of leg i from `from` (body frame) to `to` (on the floor) lifted `lift` must take so that
     * no joint turns faster than maxJointSpeed, at least minTime - see swingTimeFor
     */
    private float stepTimeFor(int i, float[] from, float[] to, float lift, float minTime) {
        if (maxJointSpeed <= 0) {
            return minTime;
        }
        LegMount mount = legs[i];
        Frames.bodyToLeg(mount, from[0], from[1], from[2], point);
        levelLegToLeg(i, point[0], point[1], point[2], point2, reachTilt);
        if (!kinematics.inverse(point2[0], point2[1], point2[2], fromAngles)) {
            return minTime;
        }
        float needed = 0;
        Frames.bodyToLeg(mount, to[0], to[1], -pose.z, point2);
        levelLegToLeg(i, point2[0], point2[1], point2[2], point2, reachTilt);
        if (kinematics.inverse(point2[0], point2[1], point2[2], toAngles)) {
            needed = SWING_MOVE_PEAK * largestJointChange(fromAngles, toAngles);
        }
        if (lift > 0) {
            levelLegToLeg(i, point[0], point[1], point[2] + lift, point2, reachTilt);
            if (kinematics.inverse(point2[0], point2[1], point2[2], toAngles)) {
                needed = Math.max(needed, SWING_LIFT_PEAK * largestJointChange(fromAngles, toAngles));
            }
        }
        return Math.max(minTime, needed / maxJointSpeed);
    }

    private static float largestJointChange(JointAngles a, JointAngles b) {
        return Math.max(Math.abs(b.coxa - a.coxa), Math.max(Math.abs(b.femur - a.femur), Math.abs(b.tibia - a.tibia)));
    }

    /**
     * Standing still: feet away from their neutral points step back there, the furthest first, under
     * the same rules as walking (no neighbour in the air, the rest keeps the centre of mass inside the
     * support polygon, foothold clear of the neighbours). The body does not move.
     */
    private void settleLegs() {
        if (hasRaisedLegs() || posture == Posture.RAISING_LEGS) {
            settleShifting();
            return;
        }
        int stanceCount = 0;
        for (int i = 0; i < legCount; i++) {
            considered[i] = phase[i] != Phase.STANCE;
            if (phase[i] == Phase.STANCE) {
                stanceCount++;
            }
        }
        while (stanceCount > 3) {
            int best = -1;
            float bestOffset = heightSpeed != 0 ? movingSettleTolerance : settleTolerance;
            for (int i = 0; i < legCount; i++) {
                if (!considered[i]) {
                    float offset = i == tiltBlockingLeg ? Float.MAX_VALUE : neutralOffset(i);
                    if (offset > bestOffset) {
                        best = i;
                        bestOffset = offset;
                    }
                }
            }
            if (best < 0) {
                break;
            }
            considered[best] = true;
            if (hasSwingingNeighbour(best) || !isStableWithout(best)) {
                continue;
            }
            neutralPoint(best, nextSwing);
            if (!isFootholdClear(best, nextSwing)) {
                continue;
            }
            swingTarget[best][0] = nextSwing[0];
            swingTarget[best][1] = nextSwing[1];
            swingTarget[best][2] = nextSwing[2];
            startSwing(best, settleDuration(), Math.max(settleStepHeight, stepHeight - SETTLE_STEP_LOWER));
            stanceCount--;
        }
    }

    /**
     * settleLegs on four legs (and on six into the quadruped stance): lifting a leg may need the body shifted towards
     * the others first (on four the other three's triangle has the middle on its edge). The feet are judged against
     * their neutral points moved by those shifts (bodyShift: the body is that far from where it was, so the feet
     * belong that much the other way) - one leg at a time, the body shifting before it when needed. When every foot
     * is in place, the body moves back - then each foot is at its neutral point.
     */
    private void settleShifting() {
        int count = 0;
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                continue;
            }
            if (phase[i] != Phase.STANCE) {
                return;     // one leg in the air at a time
            }
            count++;
        }
        if (count < 4) {
            return;
        }
        int best = -1;
        float bestOffset = heightSpeed != 0 ? movingSettleTolerance : settleTolerance;
        for (int i = 0; i < legCount; i++) {
            if (phase[i] != Phase.STANCE) {
                continue;
            }
            neutralPoint(i, point2);
            float offset = i == tiltBlockingLeg ? Float.MAX_VALUE
                    : (float) Math.hypot(footBody[i][0] - point2[0] + bodyShiftX, footBody[i][1] - point2[1] + bodyShiftY);
            if (offset > bestOffset) {
                best = i;
                bestOffset = offset;
            }
        }
        if (best < 0) {
            // the feet in place: the body back (world frame)
            float cos = (float) Math.cos(pose.yaw), sin = (float) Math.sin(pose.yaw);
            shiftBody(-bodyShiftX * cos + bodyShiftY * sin, -bodyShiftX * sin - bodyShiftY * cos, lastDt);
            return;
        }
        if (!isStableWithout(best)) {
            shiftBodyTowardsSupportWithout(best, lastDt);
            return;
        }
        neutralPoint(best, nextSwing);
        nextSwing[0] -= bodyShiftX;
        nextSwing[1] -= bodyShiftY;
        if (!isFootholdClear(best, nextSwing)) {
            return;
        }
        swingTarget[best][0] = nextSwing[0];
        swingTarget[best][1] = nextSwing[1];
        swingTarget[best][2] = nextSwing[2];
        startSwing(best, settleDuration(), Math.max(settleStepHeight, stepHeight - SETTLE_STEP_LOWER));
    }

    /** Settling steps standing (slow - nothing is in a hurry) or in a posture transition (as walking steps) */
    private float settleDuration() {
        return posture == Posture.STANDING ? settleSwingDuration : postureSwingDuration;
    }

    /** Horizontal distance of leg i's foot from its neutral point (body frame), mm */
    private float neutralOffset(int i) {
        neutralPoint(i, point2);
        float dx = footBody[i][0] - point2[0];
        float dy = footBody[i][1] - point2[1];
        return (float) Math.sqrt(dx * dx + dy * dy);
    }

    /**
     * New foothold (body frame): from the neutral point, against the direction the foot will travel
     * during stance, most of the way to the edge of reach - so the next stance is as long as possible.
     */
    private boolean chooseFoothold(int i, float[] out) {
        return chooseFoothold(i, out, true);
    }

    /** @param predict also keep clear of where the neighbours will be when the foot lands */
    private boolean chooseFoothold(int i, float[] out, boolean predict) {
        neutralPoint(i, point2);
        float ux = footVelocityX(point2[0], point2[1]);
        float uy = footVelocityY(point2[0], point2[1]);
        float speed = (float) Math.sqrt(ux * ux + uy * uy);
        if (speed < EPSILON) {
            out[0] = point2[0];
            out[1] = point2[1];
            out[2] = point2[2];
            return true;
        }
        float dx = -ux / speed, dy = -uy / speed;
        // as far ahead as the foot was behind at lift-off (stroke centring), within the limits
        float offset = Math.max(maxStepOffset, Math.min(liftBehind[i], maxCenteredStepOffset));
        float reach = Math.min(reachAlongRay(i, point2[0], point2[1], point2[2], dx, dy),
                offset / footholdFraction);
        // Shorter and shorter steps until the foothold is clear of the neighbours
        for (float fraction = footholdFraction; fraction >= 0 && reach >= 0; fraction -= 0.2f) {
            out[0] = point2[0] + dx * reach * Math.max(0, fraction);
            out[1] = point2[1] + dy * reach * Math.max(0, fraction);
            out[2] = point2[2];
            if (isFootholdClear(i, out, predict)) {
                return true;
            }
        }
        return false;
    }

    /**
     * Foothold must be allowed now, clear of where the neighbours will be when it lands, and the
     * middle of the swing must be clear of the neighbours now
     */
    private boolean isFootholdClear(int i, float[] target) {
        return isFootholdClear(i, target, true);
    }

    private boolean isFootholdClear(int i, float[] target, boolean predict) {
        if (!isFootAllowed(i, target[0], target[1], target[2])) {
            return false;
        }
        // middle of the swing - an arc around the coxa, see swingPosition
        LegMount mount = legs[i];
        Frames.bodyToLeg(mount, footBody[i][0], footBody[i][1], footBody[i][2], point);
        float a0 = (float) Math.atan2(point[1], point[0]);
        float r0 = (float) Math.sqrt(point[0] * point[0] + point[1] * point[1]);
        float z0 = point[2];
        Frames.bodyToLeg(mount, target[0], target[1], target[2], point);
        float a1 = (float) Math.atan2(point[1], point[0]);
        float r1 = (float) Math.sqrt(point[0] * point[0] + point[1] * point[1]);
        float am = (a0 + a1) / 2, rm = (r0 + r1) / 2;
        Frames.legToBody(mount, rm * (float) Math.cos(am), rm * (float) Math.sin(am), (z0 + point[2]) / 2, point);
        float mx = point[0], my = point[1], mz = point[2];
        for (int k = -1; k <= 1; k += 2) {
            int j = neighbour(i, k);
            if (!isClearOf(i, mx, my, mz, j, footBody[j])) {
                return false;
            }
            if (!predict) {
                continue;
            }
            float[] f = footBody[j];
            point[0] = f[0] + footVelocityX(f[0], f[1]) * swingDuration;
            point[1] = f[1] + footVelocityY(f[0], f[1]) * swingDuration;
            point[2] = f[2];
            if (legDistance(i, target[0], target[1], target[2], j, point[0], point[1], point[2], reachTilt) < legClearance) {
                return false;
            }
        }
        return true;
    }

    /**
     * How long until stance leg i runs out of room at the commanded velocity, s: out of reach, or too
     * close to a neighbour. Simulates the body moving ahead - neighbours move too, differently when
     * the body rotates, so their clearance can't be judged from the current positions alone.
     * Any time beyond liftAheadTime means the same to liftLegs (not lifted now) - infinity is returned
     * as soon as that is certain, the rest of the look-ahead would only cost time (on the ESP32).
     */
    private float timeToLimit(int i) {
        if (!isLegFeasibleAt(i, pose)) {
            return 0;
        }
        float liftAhead = liftAheadFor(i);
        float horizon = Math.max(URGENCY_HORIZON, liftAhead + URGENCY_STEP);
        float lo = 0, hi = -1;
        for (float t = URGENCY_STEP; t <= horizon + EPSILON; t += URGENCY_STEP) {
            if (!isLegFeasibleAt(i, stepPose(t, 1))) {
                hi = t;
                break;
            }
            lo = t;
            if (lo > liftAhead) {
                return Float.POSITIVE_INFINITY; // the result would be >= lo
            }
        }
        if (hi < 0) {
            return Float.POSITIVE_INFINITY;
        }
        for (int k = 0; k < URGENCY_SEARCH_ITERATIONS; k++) {
            float mid = (lo + hi) / 2;
            if (isLegFeasibleAt(i, stepPose(mid, 1))) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    /**
     * Stance leg i within its comfort radius, reachable and clear of both neighbours with the body
     * at the given pose
     */
    private boolean isLegFeasibleAt(int i, BodyPose at) {
        footAt(i, at, footI);
        neutralPoint(i, point2);
        float ox = footI[0] - point2[0], oy = footI[1] - point2[1];
        if (ox * ox + oy * oy > comfortRadius * comfortRadius) {
            return false;
        }
        if (!reachTilt.level) {
            // the feet in the body frame once (as legDistance would, for each neighbour: the firmware reuses the
            // IK of the reach check for leg i's segment)
            Tilt t = reachTilt;
            Frames.levelToBody(t.cr, t.sr, t.cp, t.sp, footI[0], footI[1], footI[2], bodyI);
            Frames.bodyToLeg(legs[i], bodyI[0], bodyI[1], bodyI[2], point);
            if (!isReachableInRealLeg(i, point[0], point[1], point[2]) || angles.tibia < minStanceKnee) {
                return false;
            }
            for (int k = -1; k <= 1; k += 2) {
                int j = neighbour(i, k);
                footAt(j, at, footNeighbour);
                Frames.levelToBody(t.cr, t.sr, t.cp, t.sp, footNeighbour[0], footNeighbour[1], footNeighbour[2], footNeighbour);
                if (clearance.distance(legs[i], bodyI[0], bodyI[1], bodyI[2],
                        legs[j], footNeighbour[0], footNeighbour[1], footNeighbour[2]) < legClearance) {
                    return false;
                }
            }
            return true;
        }
        Frames.bodyToLeg(legs[i], footI[0], footI[1], footI[2], point);
        if (!isReachableInLeg(i, point[0], point[1], point[2]) || angles.tibia < minStanceKnee) {
            return false;
        }
        for (int k = -1; k <= 1; k += 2) {
            int j = neighbour(i, k);
            footAt(j, at, footNeighbour);
            if (legDistance(i, footI, j, footNeighbour, reachTilt) < legClearance) {
                return false;
            }
        }
        return true;
    }

    /** Foot position in the level body frame with the body at the given pose (swing feet move with the body) */
    private void footAt(int i, BodyPose at, float[] out) {
        if (phase[i] == Phase.STANCE) {
            Frames.worldToLevel(at, footWorld[i][0], footWorld[i][1], footWorld[i][2], out);
        } else {
            out[0] = footBody[i][0];
            out[1] = footBody[i][1];
            out[2] = footBody[i][2];
        }
    }

    /** Velocity of a stance foot in the body frame: opposite to the body's own motion at that point */
    /**
     * Speed governor: the share (0..1] of the command the legs can keep up with - the body goes slower
     * smoothly instead of stopping and going (speedScale). Per leg: its stance lasts stroke / foot speed, at
     * least governorK swings (it may wait for a neighbour's swing first); stroke = landing point ahead of the
     * neutral point + room behind it, along the foot's motion. The foot speeds grow with the command, so the
     * limit is found once per command direction (vx, vy, yaw x GOVERNOR_YAW_RADIUS) and body height, and
     * reused while they stay (recomputed at most every GOVERNOR_PERIOD ticks - ~200 IK calls).
     */
    private float governor(float vx, float vy, float yawRate) {
        float yaw = yawRate * GOVERNOR_YAW_RADIUS;
        float norm = (float) Math.sqrt(vx * vx + vy * vy + yaw * yaw);
        if (governorK <= 0 || norm < EPSILON) {
            return 1;
        }
        float dx = vx / norm, dy = vy / norm, dz = yaw / norm;
        boolean same = !Float.isNaN(governorCachedLimit) && dx * governorDir[0] + dy * governorDir[1] + dz * governorDir[2] > GOVERNOR_SAME_DIRECTION
                && Math.abs(pose.z - governorHeight) < GOVERNOR_SAME_HEIGHT && stepHeight == governorStepHeight
                && Math.abs(pose.roll - governorRoll) < SAME_TILT && Math.abs(pose.pitch - governorPitch) < SAME_TILT;
        if (!same && governorLeg < 0 && (Float.isNaN(governorCachedLimit) || ++governorTicks >= GOVERNOR_PERIOD)) {
            // a new limit, one leg per tick (all at once took ~10 ms on the ESP32: ticks over 20 ms)
            governorTicks = 0;
            governorLeg = 0;
            governorPartial = Float.POSITIVE_INFINITY;
            governorNext[0] = dx;
            governorNext[1] = dy;
            governorNext[2] = dz;
            governorNextHeight = pose.z;
            governorNextRoll = pose.roll;
            governorNextPitch = pose.pitch;
        }
        if (governorLeg >= 0) {
            if (phase[governorLeg] != Phase.RAISED) {
                governorPartial = Math.min(governorPartial, governorLegLimit(governorLeg, governorNext[0], governorNext[1],
                        governorNext[2] / GOVERNOR_YAW_RADIUS));
            }
            if (++governorLeg >= legCount) {
                governorLeg = -1;
                System.arraycopy(governorNext, 0, governorDir, 0, 3);
                governorHeight = governorNextHeight;
                governorRoll = governorNextRoll;
                governorPitch = governorNextPitch;
                governorStepHeight = stepHeight;
                governorCachedLimit = governorPartial;
            }
        }
        // until the first limit is found: none (the body is still accelerating then)
        return !Float.isNaN(governorCachedLimit) && norm > governorCachedLimit ? governorCachedLimit / norm : 1;
    }

    /** Largest command (governor norm units) along the unit command (vx, vy, yawRate) leg i keeps up with */
    private float governorLegLimit(int i, float vx, float vy, float yawRate) {
        float maxAhead = maxCenteredStepOffset > maxStepOffset ? maxCenteredStepOffset : maxStepOffset;
        neutralPoint(i, governorFrom);
        float ux = -(vx - yawRate * governorFrom[1]);
        float uy = -(vy + yawRate * governorFrom[0]);
        float speed = (float) Math.sqrt(ux * ux + uy * uy);
        if (speed < EPSILON) {
            return Float.POSITIVE_INFINITY;
        }
        float tx = ux / speed, ty = uy / speed;
        float x = governorFrom[0], y = governorFrom[1], z = governorFrom[2];
        float behind = Math.min(reachAlongRay(i, x, y, z, tx, ty, false), comfortRadius);
        float ahead = Math.min(reachAlongRay(i, x, y, z, -tx, -ty, false) * footholdFraction, maxAhead);
        if (behind < 0 || ahead < 0) {
            return Float.POSITIVE_INFINITY;
        }
        governorTo[0] = x - tx * ahead;
        governorTo[1] = y - ty * ahead;
        governorFrom[0] = x + tx * behind;
        governorFrom[1] = y + ty * behind;
        float swing = stepTimeFor(i, governorFrom, governorTo, stepHeight, swingDuration);
        return (ahead + behind) / ((hasRaisedLegs() ? quadGovernorK : governorK) * swing * speed);
    }

    private float footVelocityX(float x, float y) {
        return -(commandVx - commandYawRate * y);
    }

    private float footVelocityY(float x, float y) {
        return -(commandVy + commandYawRate * x);
    }

    /**
     * Distance along a horizontal ray (body frame) from an allowed point to the edge of leg i's reach
     * or to a collision with a neighbour. -1 if the start point itself is not allowed.
     */
    private float reachAlongRay(int i, float x, float y, float z, float dx, float dy) {
        return reachAlongRay(i, x, y, z, dx, dy, true);
    }

    /** @param neighbours also stop at a neighbour's foot (where it is now); false: the reach alone */
    private float reachAlongRay(int i, float x, float y, float z, float dx, float dy, boolean neighbours) {
        if (!isFootAllowedBy(i, x, y, z, neighbours)) {
            return -1;
        }
        if (isFootAllowedBy(i, x + dx * RAY_LENGTH, y + dy * RAY_LENGTH, z, neighbours)) {
            return RAY_LENGTH;
        }
        float lo = 0, hi = RAY_LENGTH;
        for (int k = 0; k < SEARCH_ITERATIONS; k++) {
            float mid = (lo + hi) / 2;
            if (isFootAllowedBy(i, x + dx * mid, y + dy * mid, z, neighbours)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    private boolean isReachableInBody(int i, float x, float y, float z) {
        Frames.bodyToLeg(legs[i], x, y, z, point);
        return isReachableInLeg(i, point[0], point[1], point[2]);
    }

    /**
     * Foot (level leg frame: Frames.bodyToLeg of a level body frame point; the leg's real frame with reachTilt)
     * within the servo limits, at least minFootRadius from the coxa axis and with the knee
     * bent by SERVO_MARGIN at least: a straight leg is the edge of the geometry, not of a servo - the robot's
     * tibia servo goes past it (-8 deg), a stance foot stopped exactly there and rounding made the next IK fail
     * (and a straight leg is singular: tiny foot moves, huge joint moves)
     */
    private boolean isReachableInLeg(int i, float x, float y, float z) {
        if (!reachTilt.level) {
            levelLegToLeg(i, x, y, z, tilted, reachTilt);
            return isReachableInRealLeg(i, tilted[0], tilted[1], tilted[2]);
        }
        return isReachableInRealLeg(i, x, y, z);
    }

    /** isReachableInLeg in the leg's real frame */
    private boolean isReachableInRealLeg(int i, float x, float y, float z) {
        return x * x + y * y >= minFootRadius * minFootRadius
                && kinematics.isReachable(legs[i], x, y, z, angles, SERVO_MARGIN)
                && angles.tibia > SERVO_MARGIN;
    }

    /**
     * Neutral foot point of leg i on the ground (level body frame), cached per body height and tilt
     */
    private void neutralPoint(int i, float[] out) {
        // walking: for the current height, recomputed when it changes by 0.5 mm;
        // posture transitions: for a given height and coxa direction blend
        boolean followHeight = Float.isNaN(neutralSpecHeight);
        boolean stale = followHeight
                ? !Float.isNaN(neutralCachedSpec) || Math.abs(neutralHeight - (pose.z - heightBob)) > 0.5f
                : neutralCachedSpec != neutralSpecHeight;
        // the tilt moves the floor closer to some legs, further from others (NaN: never computed)
        stale |= !(Math.abs(neutralRoll - pose.roll) < SAME_TILT && Math.abs(neutralPitch - pose.pitch) < SAME_TILT);
        stale |= neutralCachedTransition != neutralTransition
                || neutralTransition && Float.compare(neutralCachedFrom, neutralSpecFrom) != 0;
        stale |= neutralCachedQuad != quadNeutral;
        if (stale || Float.isNaN(neutralHeight) || neutralCachedBlend != neutralBlend) {
            // the dance's height bob does not move them (the feet would step to its beat)
            float height = followHeight ? pose.z - heightBob : neutralSpecHeight;
            // for the body's tilt, also when called for a candidate pose (isFeasible)
            Tilt saved = reachTilt;
            reachTilt = poseTilt;
            for (int k = 0; k < legCount; k++) {
                computeNeutralPoint(k, height, neutral[k]);
            }
            if (quadNeutral) {
                centreQuadrupedNeutral(height);
            }
            reachTilt = saved;
            neutralCachedQuad = quadNeutral;
            neutralHeight = height;
            neutralRoll = pose.roll;
            neutralPitch = pose.pitch;
            neutralCachedSpec = neutralSpecHeight;
            neutralCachedBlend = neutralBlend;
            neutralCachedTransition = neutralTransition;
            neutralCachedFrom = neutralSpecFrom;
        }
        out[0] = neutral[i][0];
        out[1] = neutral[i][1];
        out[2] = -pose.z;
    }

    /**
     * Neutral point of leg i (body frame, on the ground) for the given body height, in the coxa direction
     * neutralBlend (0 = straight out sideways = leg frame X, 1 = the coxa centre): the middle of the reach;
     * for a loaded transition stage the middle of the reach common to both stage heights, at most
     * TRANSITION_RADIUS out
     */
    private void computeNeutralPoint(int i, float bodyHeight, float[] out) {
        LegMount mount = legs[i];
        float z = -bodyHeight;
        float heading = neutralBlend * mount.coxaCenter;
        if (quadNeutral && (raiseMask & (1 << i)) == 0) {
            // towards the front: clockwise on the left, seen from above
            heading += (mount.x < 0 ? -1 : 1) * (mount.y < 0 ? quadRearTurn : quadMiddleTurn);
        }
        float cos = (float) Math.cos(heading);
        float sin = (float) Math.sin(heading);
        if (!reachRange(i, bodyHeight, cos, sin, range)) {
            // tilted, the floor along this ray may be out of the leg's reach: the level body's point
            Tilt saved = reachTilt;
            reachTilt = LEVEL;
            boolean found = reachRange(i, bodyHeight, cos, sin, range);
            reachTilt = saved;
            if (!found) {
                throw new IllegalStateException("No reachable foot position at body height " + bodyHeight + " mm");
            }
        }
        float first = range[0], last = range[1];
        float d = (first + last) / 2;
        if (neutralTransition) {
            if (!Float.isNaN(neutralSpecFrom) && reachRange(i, neutralSpecFrom, cos, sin, range2)
                    && Math.max(first, range2[0]) <= Math.min(last, range2[1])) {
                first = Math.max(first, range2[0]);
                last = Math.min(last, range2[1]);
            }
            d = (first + last) / 2;
            float closer = Math.max(first + TRANSITION_MARGIN, TRANSITION_RADIUS);
            d = Math.min(d, Math.min(closer, last));
            // standing up: straight to the walking neutral point of the final height if it is fine for this
            // stage too - then no correcting step at the end
            if (posture == Posture.STANDING_UP && reachRange(i, standHeight, cos, sin, range2)) {
                float walking = (range2[0] + range2[1]) / 2;
                if (walking >= first + TRANSITION_MARGIN && walking <= last - TRANSITION_MARGIN) {
                    d = walking;
                }
            }
        }
        Frames.legToBody(mount, d * cos, d * sin, z, out);
    }

    /**
     * Quadruped neutral points: the four legs' points move together so that their centre is under the centre of
     * mass (the body origin) - as far as all stay reachable. Lifting any of the four then needs the same, small body
     * shift (their triangles' long edges cross the middle). The raised legs keep their own points (put down there).
     */
    private void centreQuadrupedNeutral(float bodyHeight) {
        float cx = 0, cy = 0;
        int n = 0;
        for (int k = 0; k < legCount; k++) {
            if ((raiseMask & (1 << k)) == 0) {
                cx += neutral[k][0];
                cy += neutral[k][1];
                n++;
            }
        }
        cx /= n;
        cy /= n;
        float lo = 0, hi = 1;
        if (isQuadrupedShiftReachable(bodyHeight, cx, cy)) {
            lo = 1;
        } else {
            for (int k = 0; k < SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                if (isQuadrupedShiftReachable(bodyHeight, cx * mid, cy * mid)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
        }
        for (int k = 0; k < legCount; k++) {
            if ((raiseMask & (1 << k)) == 0) {
                neutral[k][0] -= cx * lo;
                neutral[k][1] -= cy * lo;
            }
        }
    }

    private boolean isQuadrupedShiftReachable(float bodyHeight, float dx, float dy) {
        for (int k = 0; k < legCount; k++) {
            if ((raiseMask & (1 << k)) == 0
                    && !(isReachableInBody(k, neutral[k][0] - dx, neutral[k][1] - dy, -bodyHeight) && angles.tibia >= minStanceKnee)) {
                return false;
            }
        }
        return true;
    }

    /**
     * First and last reachable distance along (cos, sin) in leg i's frame at that body height, on a 0.5 mm
     * grid (multiples of 0.5 are exact floats), written to out[0..1]. False if nothing is reachable. The reach
     * along a ray is one interval (minFootRadius cuts off the inner part that appears high up; checked for
     * every height and both limit sets), so its edges are searched instead of scanning every sample: from a
     * reachable sample - the middle of this leg's previous range first (the edges move little between
     * calls), then a coarse scan, then every sample - outwards in growing steps, then bisection. Same result
     * as a full scan, ~20 IK calls instead of ~200 (the neutral points are recomputed every 0.5 mm of height).
     */
    private boolean reachRange(int i, float bodyHeight, float cos, float sin, float[] out) {
        float z = -bodyHeight;
        int samples = (int) (RobotGeometry.MAX_LEG_LENGTH / 0.5f) + 1;
        out[0] = -1;
        out[1] = -1;
        int inside = -1;
        int hint = reachHint[i];
        if (hint >= 0 && hint < samples && isReachableAtSample(i, hint, cos, sin, z)) {
            inside = hint;
        }
        for (int k = 0; inside < 0 && k < samples; k += REACH_COARSE_STEP) {
            if (isReachableAtSample(i, k, cos, sin, z)) {
                inside = k;
            }
        }
        for (int k = 0; inside < 0 && k < samples; k++) {
            if (isReachableAtSample(i, k, cos, sin, z)) {
                inside = k;
            }
        }
        if (inside < 0) {
            return false;
        }
        int lowest = reachEdge(i, inside, -1, samples, cos, sin, z);
        int highest = reachEdge(i, inside, 1, samples, cos, sin, z);
        reachHint[i] = (lowest + highest) / 2;
        out[0] = lowest * 0.5f;
        out[1] = highest * 0.5f;
        return true;
    }

    /** The last reachable sample from the reachable sample `inside` in `direction` (-1 / 1) */
    private int reachEdge(int i, int inside, int direction, int samples, float cos, float sin, float z) {
        // reachable at `in`, not at `out` (or out of the grid)
        int in = inside, out;
        for (int step = 1; ; step *= 2) {
            out = in + direction * step;
            if (out < 0 || out >= samples) {
                out = direction < 0 ? -1 : samples;
                break;
            }
            if (!isReachableAtSample(i, out, cos, sin, z)) {
                break;
            }
            in = out;
        }
        while (Math.abs(out - in) > 1) {
            int mid = (in + out) / 2;
            if (isReachableAtSample(i, mid, cos, sin, z)) {
                in = mid;
            } else {
                out = mid;
            }
        }
        return in;
    }

    private boolean isReachableAtSample(int i, int k, float cos, float sin, float z) {
        float d = k * 0.5f;
        return isReachableInLeg(i, d * cos, d * sin, z);
    }

    /**
     * Level leg frame (Frames.bodyToLeg of a level body frame point) -> leg i's real frame with the body tilted by
     * t; out may be the input
     */
    private void levelLegToLeg(int i, float x, float y, float z, float[] out, Tilt t) {
        if (t.level) {
            out[0] = x;
            out[1] = y;
            out[2] = z;
            return;
        }
        Frames.legToBody(legs[i], x, y, z, out);
        Frames.levelToBody(t.cr, t.sr, t.cp, t.sp, out[0], out[1], out[2], out);
        Frames.bodyToLeg(legs[i], out[0], out[1], out[2], out);
    }

    /** The inverse of levelLegToLeg */
    private void legToLevelLeg(int i, float x, float y, float z, float[] out, Tilt t) {
        if (t.level) {
            out[0] = x;
            out[1] = y;
            out[2] = z;
            return;
        }
        Frames.legToBody(legs[i], x, y, z, out);
        Frames.bodyToLevel(t.cr, t.sr, t.cp, t.sp, out[0], out[1], out[2], out);
        Frames.bodyToLeg(legs[i], out[0], out[1], out[2], out);
    }

    // ---------------------------------------------------------------- stability

    private boolean isStableWithout(int lifted) {
        polygon.clear();
        for (int i = 0; i < legCount; i++) {
            if (i != lifted && phase[i] == Phase.STANCE) {
                polygon.add(footWorld[i][0], footWorld[i][1]);
            }
        }
        polygon.build();
        if (polygon.margin(pose.x, pose.y) < requiredMargin()) {
            return false;
        }
        // Where the centre of mass will be when the leg lands
        float cos = (float) Math.cos(pose.yaw);
        float sin = (float) Math.sin(pose.yaw);
        float dx = commandVx * swingDuration;
        float dy = commandVy * swingDuration;
        return polygon.margin(pose.x + dx * cos - dy * sin, pose.y + dx * sin + dy * cos) >= requiredMargin();
    }

    private float currentStabilityMargin() {
        polygon.clear();
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.STANCE) {
                polygon.add(footWorld[i][0], footWorld[i][1]);
            }
        }
        polygon.build();
        return polygon.margin(pose.x, pose.y);
    }

    // ---------------------------------------------------------------- output

    private void updateFeet() {
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                raisedFoot(i);
            } else {
                if (phase[i] == Phase.STANCE) {
                    float[] foot = footWorld[i];
                    Frames.worldToLevel(pose, foot[0], foot[1], foot[2], footBody[i]);
                } else {
                    swingPosition(i, footBody[i]);
                }
                Frames.bodyToLeg(legs[i], footBody[i][0], footBody[i][1], footBody[i][2], footLeg[i]);
                levelLegToLeg(i, footLeg[i][0], footLeg[i][1], footLeg[i][2], footLeg[i], poseTilt);
            }
            if (kinematics.inverse(footLeg[i][0], footLeg[i][1], footLeg[i][2], angles)) {
                jointNow[i][0] = angles.coxa;
                jointNow[i][1] = angles.femur;
                jointNow[i][2] = angles.tibia;
            }
        }
    }

    public BodyPose getPose() {
        return pose;
    }

    public int getLegCount() {
        return legCount;
    }

    public Phase getPhase(int i) {
        return phase[i];
    }

    /** Foot position of stance leg i in the world frame - do not modify */
    public float[] getFootWorld(int i) {
        return footWorld[i];
    }

    /** Foot position of leg i in the level body frame (z + pose.z = height above the floor) - do not modify */
    public float[] getFootInBodyFrame(int i) {
        return footBody[i];
    }

    /** Foot position of leg i in its own frame (input for IK) - do not modify */
    public float[] getFootInLegFrame(int i) {
        return footLeg[i];
    }

    /** Landing point of swing leg i in the level body frame (z = ground) - do not modify */
    public float[] getSwingTarget(int i) {
        return swingTarget[i];
    }

    /** 1 = moving at the commanded speed, 0 = blocked by a leg's range of motion */
    public float getStepHeight() {
        return stepHeight;
    }

    /**
     * Highest foot lift the servos allow at every leg's neutral point at the current height, mm (at most
     * MAX_STEP_SEARCH) - higher steps are cut there anyway (see swingPosition). For a remote's slider.
     */
    public float maxStepHeight() {
        float result = MAX_STEP_SEARCH;
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                continue;
            }
            neutralPoint(i, point2);
            Frames.bodyToLeg(legs[i], point2[0], point2[1], point2[2], footI);
            if (isReachableInLeg(i, footI[0], footI[1], footI[2] + result)) {
                continue;
            }
            float lo = 0, hi = result;
            for (int k = 0; k < SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                if (isReachableInLeg(i, footI[0], footI[1], footI[2] + mid)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            result = lo;
        }
        return result;
    }

    public float getSpeedScale() {
        return speedScale;
    }

    /** The speed governor's share of the command in the last tick (1 = not limited) */
    public float getGovernorScale() {
        return governorScale;
    }

    /**
     * Body tilt to reach while standing (rad; the combined angle is limited to maxTilt) - see BodyPose for the
     * directions. It has priority over walking; lying down / standing up level the body first.
     */
    public GaitPlanner setBodyTilt(float roll, float pitch) {
        float angle = (float) Math.sqrt(roll * roll + pitch * pitch);
        if (angle > maxTilt) {
            roll *= maxTilt / angle;
            pitch *= maxTilt / angle;
        }
        tiltRoll = roll;
        tiltPitch = pitch;
        return this;
    }

    public float getMaxTilt() {
        return maxTilt;
    }

    /** @param governorK stance time at least this many swings (0 = no governor) */
    public GaitPlanner setGovernorK(float governorK) {
        this.governorK = governorK;
        governorCachedLimit = Float.NaN;
        governorLeg = -1;
        return this;
    }

    /** Distance of the centre of mass from the edge of the support polygon, mm (negative = falling) */
    public float getStabilityMargin() {
        return stabilityMargin;
    }

    /** Support polygon of the last stability evaluation (world frame) */
    public SupportPolygon getSupportPolygon() {
        currentStabilityMargin();
        return polygon;
    }

    /**
     * Human readable state of every leg and why stance legs are not lifted - for debugging and tuning.
     * Allocates, don't call every tick on the robot.
     */
    public String describeLegs() {
        StringBuilder sb = new StringBuilder();
        currentStabilityMargin();
        for (int i = 0; i < legCount; i++) {
            sb.append(i).append(':').append(phase[i]);
            if (phase[i] == Phase.STANCE) {
                float time = timeToLimit(i);
                sb.append(String.format(" limitIn=%.2fs", time));
                if (hasSwingingNeighbour(i)) {
                    sb.append(" neighbourInAir");
                }
                if (!isStableWithout(i)) {
                    sb.append(" unstableWithout");
                }
                if (!chooseFoothold(i, nextSwing)) {
                    sb.append(" noFoothold");
                }
            } else {
                sb.append(String.format(" progress=%.2f", phase[i] == Phase.RAISED ? raiseProgress[i] : swingProgress[i]));
            }
            sb.append(" | ");
        }
        sb.append(String.format("margin=%.1f scale=%.2f", stabilityMargin, speedScale));
        return sb.toString();
    }

    /**
     * Which constraint stops the body from moving a small step with the current command, null if none.
     * For debugging and tuning - allocates.
     */
    public String describeBlock(float dt) {
        currentStabilityMargin();
        BodyPose next = stepPose(dt, 0.05f);
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                continue;
            }
            if (phase[i] != Phase.STANCE) {
                Frames.bodyToLeg(legs[i], swingTarget[i][0], swingTarget[i][1], -next.z, point);
                if (!isReachableInLeg(i, point[0], point[1], point[2])) {
                    return "landing point of leg " + i + " out of reach";
                }
                candidateFoot[i][0] = footBody[i][0];
                candidateFoot[i][1] = footBody[i][1];
                candidateFoot[i][2] = footBody[i][2];
                continue;
            }
            Frames.worldToLevel(next, footWorld[i][0], footWorld[i][1], footWorld[i][2], candidateFoot[i]);
            Frames.bodyToLeg(legs[i], candidateFoot[i][0], candidateFoot[i][1], candidateFoot[i][2], point);
            if (!isReachableInLeg(i, point[0], point[1], point[2])) {
                return "leg " + i + " out of reach (" + angles + ")";
            }
        }
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                continue;
            }
            int j = next(i);
            float after = legDistance(i, candidateFoot[i], j, candidateFoot[j], poseTilt);
            float before = legDistance(i, footBody[i], j, footBody[j], poseTilt);
            if (after < legClearance && after < before - EPSILON) {
                return String.format("legs %d-%d clearance %.1f -> %.1f", i, j, before, after);
            }
        }
        float floor = requiredMargin() / 2;
        float before = polygon.margin(pose.x, pose.y);
        float after = polygon.margin(next.x, next.y);
        if (after < floor && after < before - EPSILON) {
            return String.format("stability %.1f -> %.1f", before, after);
        }
        return null;
    }

    /** Top view distance between leg i and the next leg (i + 1 on six legs), mm; infinite for a RAISED leg */
    public float getNeighbourDistance(int i) {
        if (phase[i] == Phase.RAISED) {
            return Float.POSITIVE_INFINITY;
        }
        int j = next(i);
        return legDistance(i, footBody[i], j, footBody[j], poseTilt);
    }

    public float getLegClearance() {
        return legClearance;
    }

    public float getMinStabilityMargin() {
        return requiredMargin();
    }

    public GaitPlanner setMaxAcceleration(float maxAcceleration) {
        this.maxAcceleration = maxAcceleration;
        return this;
    }

    public GaitPlanner setRestHeight(float restHeight) {
        this.restHeight = restHeight;
        return this;
    }

    public float getRestHeight() {
        return restHeight;
    }

    public GaitPlanner setMaxBodyHeight(float maxBodyHeight) {
        this.maxBodyHeight = maxBodyHeight;
        return this;
    }

    public float getMaxBodyHeight() {
        return maxBodyHeight;
    }

    /** @param maxJointSpeed rad/s, 0 = no limit */
    public GaitPlanner setMaxJointSpeed(float maxJointSpeed) {
        this.maxJointSpeed = maxJointSpeed;
        return this;
    }

    /** @param minStanceKnee rad, 0 = only the geometric limit */
    public GaitPlanner setMinStanceKnee(float minStanceKnee) {
        this.minStanceKnee = minStanceKnee;
        return this;
    }

    /** @param maxCenteredStepOffset mm, 0 = no stroke centring */
    public GaitPlanner setMaxCenteredStepOffset(float maxCenteredStepOffset) {
        this.maxCenteredStepOffset = maxCenteredStepOffset;
        return this;
    }

    public GaitPlanner setMinFootRadius(float minFootRadius) {
        this.minFootRadius = minFootRadius;
        return this;
    }

    public GaitPlanner setSwingDuration(float swingDuration) {
        this.swingDuration = swingDuration;
        return this;
    }

    public GaitPlanner setStepHeight(float stepHeight) {
        this.stepHeight = stepHeight;
        return this;
    }

    public GaitPlanner setLiftAheadTime(float liftAheadTime) {
        this.liftAheadTime = liftAheadTime;
        return this;
    }

    public GaitPlanner setFootholdFraction(float footholdFraction) {
        this.footholdFraction = footholdFraction;
        return this;
    }

    public GaitPlanner setMinStabilityMargin(float minStabilityMargin) {
        this.minStabilityMargin = minStabilityMargin;
        return this;
    }
}
