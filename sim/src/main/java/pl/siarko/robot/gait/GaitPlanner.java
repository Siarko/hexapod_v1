package pl.siarko.robot.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.JointLimits;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.LegMount;
import pl.siarko.robot.RobotGeometry;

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
     * STANDING. The transitions go in stages of ~20 mm (PostureMachine.STAGE_HEIGHT): every foot steps to the neutral point of the
     * next stage height (and coxa direction, blended between sideways and the coxa centre), then the body
     * moves to that height on the planted feet. The feet never slide - the legs never carry the body far
     * from a comfortable pose (one big height change on splayed legs bent the servos and dragged the feet
     * on the real robot). A stage's foothold is reachable over the whole stage (at its start and end
     * height) and no further out than 115 mm (NeutralPoints.TRANSITION_RADIUS - less torque when the body is low). Loaded legs
     * keep the walking coxa direction (most room between the legs); the far, sideways rest points are
     * reached only in the air while the belly carries the body: standing up first pulls the hovering feet
     * in, lying down spreads them out only after the belly is down.
     * RAISING_LEGS / LOWERING_LEGS: into / out of the quadruped mode (setQuadruped), standing - see PostureMachine.update.
     */
    public enum Posture {RESTING, STANDING_UP, STANDING, LYING_DOWN, RAISING_LEGS, LOWERING_LEGS}

    /** The robot's control period, s (firmware ControlLoop: 50 Hz) - the simulator ticks the planner at it too */
    public static final float TICK = 0.02f;
    /** Iterations of every bisection search - 2^-12 of the searched range */
    static final int SEARCH_ITERATIONS = 12;
    /** Longest distance searched along a ray when looking for the edge of a leg's reach, mm */
    private static final float RAY_LENGTH = 150;
    private static final float MIN_BODY_HEIGHT = 5;
    static final float EPSILON = 1e-4f;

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
    /** Bisection steps of timeToLimit: 3 ms is plenty to order the legs (more steps cost the ESP32 its slowest ticks) */
    private static final int URGENCY_SEARCH_ITERATIONS = 5;
    /** Speed of the automatic body shift towards the remaining feet before a leg can be lifted, mm/s */
    private static final float BODY_SHIFT_SPEED = 20;
    /**
     * A stance foot goes at most this far beyond comfortRadius from its neutral point - further the body waits,
     * mm. comfortRadius alone only made a leg urgent: at 160 mm/s and 80 mm body height the body dragged two
     * neighbours that couldn't step to ~95 mm, where one found no foothold and the other could not be lifted
     * (the robot stalled every few steps).
     */
    private static final float STANCE_OFFSET_MARGIN = 10;
    /** Speed scale below this: the body is blocked, waiting for the legs */
    static final float BLOCKED_SCALE = 0.05f;
    /** Below this rotation (rad) a body move is a straight line - the arc formula would divide by ~0 */
    private static final float ARC_MIN_TURN = 1e-4f;
    /** maxStepHeight searches up to this, mm */
    private static final float MAX_STEP_SEARCH = 60;
    /** How fast the body tilts, rad/s */
    private static final float TILT_RATE = (float) Math.toRadians(45);
    /** Bisection steps of a tilt step blocked by the reach: 1/64 of a step is enough (12 made slow ticks on the ESP32) */
    private static final int TILT_SEARCH_ITERATIONS = 6;
    /** The neutral points and the governor's limit are found again when the tilt changes by this, rad */
    static final float SAME_TILT = (float) Math.toRadians(1);
    /** A leg that blocks levelling steps only if its neutral point is at least this far, mm (else it would not help) */
    private static final float SETTLE_MIN_OFFSET = 2;

    private final GaitConfig config = new GaitConfig();
    final Governor governor = new Governor(this, config);
    private final LegKinematics kinematics;
    private final LegMount[] legs;
    /** Servo travel of each leg */
    private final JointLimits[] limits;
    private final int legCount;

    // --- state ---
    private final BodyPose pose = new BodyPose();
    final Phase[] phase;
    /** Valid for stance legs: fixed foot position on the ground */
    final float[][] footWorld;
    /** Current foot position in the level body frame - all legs */
    final float[][] footBody;
    /** Current foot position in each leg's frame - input for IK */
    private final float[][] footLeg;
    /** The legs in the air (SWING) */
    final SwingLegs swingLegs;
    /** Each leg's swing (SwingLegs.swings) */
    final SwingLegs.Swing[] swings;
    /** Joint angles of each leg's current foot position (coxa, femur, tibia) - the joint speed limit */
    private final float[][] jointNow;
    /** The legs' neutral points */
    final NeutralPoints neutral;
    /** Postures and their transitions, the mode flags */
    final PostureMachine postures;
    /** Legs the quadruped mode raises: the front pair (the largest mount y) */
    private final int raiseMask;
    /** Stepping on six legs / on four */
    final LiftScheduler lifts;
    private final Crawl crawl;
    /** The legs out of the gait (RAISED) */
    final RaisedLegs raised;
    /** Dance (setHeightBob): the body height moved from its base (mm), wanted and now (rate limited) */
    private float heightBobWanted = 0, heightBob = 0;
    /** How far shiftBody moved the body since the last motion command (level body frame), mm - see settleShifting */
    float bodyShiftX, bodyShiftY;

    /** Velocity the body moves with: the command, limited in acceleration */
    float commandVx, commandVy, commandYawRate;
    /** Body height speed, mm/s, limited in acceleration */
    float heightSpeed = 0;
    /** This tick's height change was cut short by a leg's reach (moveHeight) - for the PostureMachine (update) */
    boolean heightLimited = false;
    /** How long no motion has been commanded, s */
    float idleTime = 0;
    float lastDt = 0;
    float speedScale = 1;
    /** Body tilt wanted (setBodyTilt), rad */
    float tiltRoll = 0, tiltPitch = 0;
    /**
     * The floor's slope relative to gravity (setFloorSlope): the centre of mass's shift along the floor per mm of body
     * height, level frame (x right, y forward) - 0 = a level floor
     */
    float slopeX = 0, slopeY = 0;
    /**
     * On four legs: the centre of mass's offset from the body origin (level body frame, mm) - the raised and turned
     * legs moved their mass (updateComOffset); 0 on six legs (their stance is symmetric about the origin)
     */
    float comOffsetX = 0, comOffsetY = 0;
    private final float[] comScratch = new float[3];
    /**
     * The body's tilt (pose.roll / pitch) and a candidate pose's; the reach checks use poseTilt - the candidate's
     * inside isFeasible, the pose's everywhere else
     */
    final Tilt poseTilt = new Tilt();
    private final Tilt candidateTilt = new Tilt();
    /**
     * Levelling is blocked by this stance leg (-1 = not blocked): the feet stepped while the body was tilted and
     * this one would leave its reach - it steps to its neutral point (walking: as the most urgent leg)
     */
    int tiltBlockingLeg = -1;
    /** At least this many feet stay on the ground (a lift leaves the rest a support polygon) */
    static final int MIN_STANCE_LEGS = 3;
    /** feasibility: no reason against the pose / one that is not a single stance leg (clearance, stability) */
    private static final int FEASIBLE = -1, INFEASIBLE = -2;
    /** The speed governor's share of the command in the last tick */
    private float governorScale = 1;
    private float stabilityMargin = 0;

    // --- scratch ---
    private final BodyPose candidate = new BodyPose();
    /** The joint angles of the last reach check (Reach.angles - the same object) and other IK / FK scratch */
    private final JointAngles angles;
    private final float[] point = new float[3];
    private final float[] point2 = new float[3];
    /** isFeasible: a centre of mass (centreOfMass) */
    private final float[] com = new float[2];
    /** Feet back to their neutral points when idle */
    private final Settler settler;
    /** Support polygon, stability margins */
    final Stability stability;
    private final LegClearance clearance;
    /** Where the feet can go */
    final Reach reach;
    private final float[][] candidateFoot;
    private final float[] footI = new float[3];
    private final float[] footNeighbour = new float[3];
    private final float[] bodyI = new float[3];

    public GaitPlanner() {
        this(LegKinematics.DEFAULT, RobotGeometry.LEGS);
    }

    /** With the simulator's symmetric servo travel (JointLimits.simulator) */
    public GaitPlanner(LegKinematics kinematics, LegMount[] legs) {
        this(kinematics, legs, JointLimits.simulator(legs));
    }

    /**
     * @param legs   mounts, numbered around the body (neighbours are i-1 and i+1)
     * @param limits servo travel of each leg - the planner never plans a pose outside it; read live (the robot's
     *               calibration may change them between ticks)
     */
    public GaitPlanner(LegKinematics kinematics, LegMount[] legs, JointLimits[] limits) {
        this.kinematics = kinematics;
        this.legs = legs;
        this.limits = limits;
        this.legCount = legs.length;
        this.phase = new Phase[legCount];
        this.footWorld = new float[legCount][3];
        this.footBody = new float[legCount][3];
        this.footLeg = new float[legCount][3];
        this.swingLegs = new SwingLegs(this, config, kinematics, legs);
        this.swings = swingLegs.swings;
        this.jointNow = new float[legCount][3];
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
        this.neutral = new NeutralPoints(this, config, legs, raiseMask);
        this.postures = new PostureMachine(this, config);
        this.raised = new RaisedLegs(this, config, kinematics, legs, limits, raiseMask);
        this.settler = new Settler(this, config, legCount);
        this.lifts = new LiftScheduler(this, config, legCount);
        this.crawl = new Crawl(this, config, legCount);
        this.stability = new Stability(this, config, legCount);
        this.clearance = new LegClearance(kinematics);
        this.reach = new Reach(kinematics, legs, limits, config, clearance);
        this.angles = reach.angles;
        this.candidateFoot = new float[legCount][3];
    }

    /**
     * Stand at the world origin: body at the given height, every foot at its neutral point.
     */
    public void reset(float bodyHeight) {
        postures.reset();
        crawl.reset();
        neutral.setQuad(false);
        heightBob = heightBobWanted = 0;
        raised.reset();
        bodyShiftX = bodyShiftY = 0;
        neutral.walking();
        heightSpeed = 0;
        pose.set(0, 0, bodyHeight, 0);
        poseTilt.set(0, 0);
        tiltRoll = tiltPitch = 0;
        slopeX = slopeY = 0;
        tiltBlockingLeg = -1;
        for (int i = 0; i < legCount; i++) {
            neutralPoint(i, point);
            Frames.levelToWorld(pose, point[0], point[1], point[2], footWorld[i]);
            phase[i] = Phase.STANCE;
            swings[i].liftBehind = 0;
            swings[i].rest = 0;
        }
        commandVx = commandVy = commandYawRate = 0;
        idleTime = 0;
        speedScale = 1;
        updateFeet();
        stabilityMargin = stability.margin();
    }

    /** Lie on the floor in the rest pose (restHeight), as if lying down had just finished */
    public void resetResting() {
        reset(config.restHeight - config.restFootLift);
        postures.resting();
        for (int i = 0; i < legCount; i++) {
            neutralPoint(i, point);
            Frames.levelToWorld(pose, point[0], point[1], point[2], footWorld[i]);
        }
        updateFeet();
        stabilityMargin = stability.margin();
    }

    public Posture getPosture() {
        return postures.posture;
    }

    /** Get up from RESTING (or stop lying down) to the given body height, mm */
    public void standUp(float bodyHeight) {
        postures.standUp(bodyHeight);
    }

    /**
     * Stop and lie down on the floor (from STANDING or while standing up). In the quadruped mode (or on the way
     * into / out of it) the raised legs are put down first, the mode is left.
     */
    public void lieDown() {
        postures.lieDown();
    }

    /**
     * Walk on four legs (true): standing, the four legs left step to their quadruped neutral points, then the
     * front legs go up one after the other and stay there (raisedCoxaTurn, raisedFemur, raisedTibia) - or back on
     * six (false): the front legs down one after the other, then every foot to the six legs neutral points. Asked
     * while lying or standing up: it happens once standing. A transition always finishes; the other one follows.
     */
    public void setQuadruped(boolean on) {
        postures.setQuadruped(on);
    }

    /** In the quadruped mode: the front legs held up (STANDING) */
    public boolean isQuadruped() {
        return postures.quad;
    }

    public boolean isQuadrupedWanted() {
        return postures.quadWanted;
    }

    /**
     * Standing on four legs, no transition: the dance hooks act (setRaisedOffset, setHeightBob) - isQuadruped() stays
     * true while the legs go down
     */
    public boolean canDance() {
        return postures.quad && postures.posture == Posture.STANDING;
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
        updateComOffset();
        boolean standing = postures.posture == Posture.STANDING;
        // the tilt first (it has priority), walking takes the reach left; the posture
        // transitions level the body first
        tilt(dt, standing ? walkingTilt(tiltRoll) : 0, standing ? walkingTilt(tiltPitch) : 0);
        boolean crawling = crawl.isActive();
        if (standing && !crawling) {
            governorScale = governor.scale(vx, vy, yawRate);
            vx *= governorScale;
            vy *= governorScale;
            yawRate *= governorScale;
        } else {
            governorScale = 1;
        }
        accelerate(dt, standing ? vx : 0, standing ? vy : 0, standing ? yawRate : 0);
        heightSpeed = approach(heightSpeed, standing ? vz : postures.speed(),
                (standing ? config.maxHeightAcceleration : config.postureHeightAcceleration) * dt);

        heightLimited = heightSpeed != 0 && moveHeight(dt * heightSpeed);
        if (heightBob != 0 || heightBobWanted != 0) {
            heightLimited |= moveHeightBob(dt);
        }
        // on four legs the crawl moves the body (shifts between its steps) and the legs, standing still too
        if (crawling) {
            crawl.moveBody(dt);
        } else {
            crawl.inactive();
            moveBody(dt);
        }
        swingLegs.advance(dt);
        raised.advance(dt);
        if (isMovingCommanded()) {
            idleTime = 0;
            bodyShiftX = bodyShiftY = 0;
            if (crawling) {
                crawl.step();
            } else if (!hasRaisedLegs()) {
                lifts.liftLegs(dt);
            }
        } else {
            idleTime += dt;
            if (crawling) {
                crawl.step();
            } else if (postures.shouldSettle()) {
                settler.settle();
            }
        }
        postures.update();
        updateFeet();
        stabilityMargin = stability.margin();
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
        SupportPolygon support = stability.support();
        tiltBlockingLeg = -1;
        int verdict = tiltFeasibility(nextRoll, nextPitch, support);
        if (verdict != FEASIBLE) {
            if (roll == 0 && pitch == 0 && verdict >= 0 && neutralOffset(verdict) > SETTLE_MIN_OFFSET) {
                tiltBlockingLeg = verdict;
            }
            // beyond the reach: towards the furthest feasible tilt on the way from level to the candidate - the
            // body slides along the edge of its reach towards the target (a step towards a target beyond it would
            // find nothing feasible and the body would stick)
            float lo = 0, hi = 1;
            for (int i = 0; i < TILT_SEARCH_ITERATIONS; i++) {
                float mid = (lo + hi) / 2;
                if (isTiltFeasible(nextRoll * mid, nextPitch * mid, support)) {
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
            if (!isTiltFeasible(pose.roll + dr, pose.pitch + dp, support)) {
                for (int i = 0; i < TILT_SEARCH_ITERATIONS; i++) {
                    float mid = (lo + hi) / 2;
                    if (isTiltFeasible(pose.roll + dr * mid, pose.pitch + dp * mid, support)) {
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

    private boolean isTiltFeasible(float roll, float pitch, SupportPolygon support) {
        return tiltFeasibility(roll, pitch, support) == FEASIBLE;
    }

    /** feasibility of the body tilted to (roll, pitch) */
    private int tiltFeasibility(float roll, float pitch, SupportPolygon support) {
        candidate.set(pose);
        candidate.roll = roll;
        candidate.pitch = pitch;
        return feasibility(candidate, support, -1);
    }

    /** Body velocity towards the command, changing by at most the acceleration limits */
    private void accelerate(float dt, float vx, float vy, float yawRate) {
        float dx = vx - commandVx, dy = vy - commandVy;
        float change = (float) Math.sqrt(dx * dx + dy * dy);
        float limit = config.maxAcceleration * dt;
        if (change <= limit) {
            commandVx = vx;
            commandVy = vy;
        } else {
            commandVx += dx * limit / change;
            commandVy += dy * limit / change;
        }
        commandYawRate = approach(commandYawRate, yawRate, config.maxYawAcceleration * dt);
    }

    /**
     * The wanted tilt's roll or pitch, scaled down on four legs while walking so that the tilt as a whole is at most
     * quadWalkTilt (the crawl jams tilted more - the harness); standing (dancing) the full tilt
     */
    private float walkingTilt(float angle) {
        if (!crawl.isActive() || !isMovingCommanded()) {
            return angle;
        }
        float whole = (float) Math.sqrt(tiltRoll * tiltRoll + tiltPitch * tiltPitch);
        return whole > config.quadWalkTilt ? angle * config.quadWalkTilt / whole : angle;
    }

    /** value moved towards target by at most step */
    static float approach(float value, float target, float step) {
        if (Math.abs(target - value) <= step) {
            return target;
        }
        return value + (target > value ? step : -step);
    }

    boolean isMovingCommanded() {
        return commandVx != 0 || commandVy != 0 || commandYawRate != 0;
    }

    // ---------------------------------------------------------------- body motion

    private void moveBody(float dt) {
        if (!isMovingCommanded()) {
            speedScale = 1;
            return;
        }
        SupportPolygon support = stability.support();
        float scale = 1;
        if (!isFeasible(stepPose(dt, 1), support)) {
            // Bisection: lo is always feasible (current pose), hi never is
            float lo = 0, hi = 1;
            for (int i = 0; i < SEARCH_ITERATIONS; i++) {
                float mid = (lo + hi) / 2;
                if (isFeasible(stepPose(dt, mid), support)) {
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

    /** @return the change was cut short: the full one is not feasible (a leg's reach) */
    private boolean moveHeight(float dz) {
        float top = postures.quad ? Math.min(config.maxBodyHeight, config.quadMaxHeight) : config.maxBodyHeight;
        if (dz > 0 && pose.z + dz > top) {
            dz = Math.max(0, top - pose.z);
        }
        if (postures.quad && dz < 0 && pose.z + dz < config.quadMinHeight) {
            dz = Math.min(0, config.quadMinHeight - pose.z);
        }
        SupportPolygon support = stability.support();
        float lo = 0, hi = 1;
        candidate.set(pose);
        candidate.z = Math.max(MIN_BODY_HEIGHT, pose.z + dz);
        boolean limited = !isFeasible(candidate, support);
        if (limited) {
            for (int i = 0; i < SEARCH_ITERATIONS; i++) {
                float mid = (lo + hi) / 2;
                candidate.set(pose);
                candidate.z = Math.max(MIN_BODY_HEIGHT, pose.z + dz * mid);
                if (isFeasible(candidate, support)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            candidate.set(pose);
            candidate.z = Math.max(MIN_BODY_HEIGHT, pose.z + dz * lo);
        }
        pose.z = candidate.z;
        return limited;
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
    boolean isFeasible(BodyPose candidatePose, SupportPolygon support) {
        return feasibility(candidatePose, support, -1) == FEASIBLE;
    }

    /**
     * isFeasible, except that stance leg `lifted` (about to be lifted: the crawl's shift for its step) may go beyond
     * its comfort radius - its reach still counts
     */
    boolean isFeasibleLifting(BodyPose candidatePose, SupportPolygon support, int lifted) {
        return feasibility(candidatePose, support, lifted) == FEASIBLE;
    }

    /**
     * isFeasible with the reason: FEASIBLE, the stance leg that makes it infeasible (out of its reach...) or INFEASIBLE
     * (something else - clearance, stability); `lifted`: see isFeasibleLifting (-1 = none)
     */
    private int feasibility(BodyPose candidatePose, SupportPolygon support, int lifted) {
        candidateTilt.set(candidatePose.roll, candidatePose.pitch);
        return feasibilityTilted(candidatePose, support, lifted);
    }

    /** feasibility, candidateTilt set */
    private int feasibilityTilted(BodyPose candidatePose, SupportPolygon support, int lifted) {
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                continue;   // its joints don't follow the body
            }
            if (phase[i] != Phase.STANCE) {
                candidateFoot[i][0] = footBody[i][0];
                candidateFoot[i][1] = footBody[i][1];
                candidateFoot[i][2] = footBody[i][2];
                // The landing point is on the floor - a height change moves it in the body frame
                Frames.bodyToLeg(legs[i], swings[i].target[0], swings[i].target[1], -candidatePose.z, point);
                if (!reach.inLeg(i, point[0], point[1], point[2], candidateTilt)) {
                    return INFEASIBLE;
                }
                // a tilt turns the body under the swing foot (it stays put in the level frame): the foot and the
                // swing's start (its joint space fallback, see SwingLegs.position) must stay reachable
                if (candidateTilt.roll != poseTilt.roll || candidateTilt.pitch != poseTilt.pitch) {
                    if (!reach.inBody(i, footBody[i][0], footBody[i][1], footBody[i][2], candidateTilt)
                            || !reach.inBody(i, swings[i].start[0], swings[i].start[1], swings[i].start[2], candidateTilt)) {
                        return INFEASIBLE;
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
            if (!reach.inRealLeg(i, point[0], point[1], point[2])) {
                return i;
            }
            // the joints of a stance leg follow the body - no faster than the servos can (angles: from the IK above)
            if (config.maxJointSpeed > 0 && lastDt > 0) {
                float step = config.maxJointSpeed * lastDt;
                if (Math.abs(angles.coxa - jointNow[i][0]) > step || Math.abs(angles.femur - jointNow[i][1]) > step
                        || Math.abs(angles.tibia - jointNow[i][2]) > step) {
                    return i;
                }
            }
            // the knee no straighter than minStanceKnee (angles: still from the IK above)
            if (angles.tibia < config.minStanceKnee && angles.tibia < jointNow[i][2]) {
                return i;
            }
            // (after the joint checks: neutralPoint may recompute and overwrite `angles`)
            // the body waits for a leg that can't step instead of dragging it to the edge of its reach
            if (i == lifted) {
                continue;
            }
            neutralPoint(i, point2);
            float ax = candidateFoot[i][0] - point2[0], ay = candidateFoot[i][1] - point2[1];
            float after = ax * ax + ay * ay;
            float stanceLimit = config.comfortRadius + STANCE_OFFSET_MARGIN;
            if (after > stanceLimit * stanceLimit) {
                float bx = footBody[i][0] - point2[0], by = footBody[i][1] - point2[1];
                if (after > bx * bx + by * by) {
                    return i;
                }
            }
        }
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                continue;
            }
            int j = nextLeg(i);
            float after = reach.legDistance(i, candidateFoot[i], j, candidateFoot[j], candidateTilt);
            if (after < config.legClearance && after < reach.legDistance(i, footBody[i], j, footBody[j], poseTilt) - EPSILON) {
                return INFEASIBLE;
            }
        }
        // Lift-off decisions predict where the body goes; if the command changes mid-swing the
        // prediction is wrong - never let the body move closer to tipping over than this
        float floor = stability.required() / 2;
        centreOfMass(pose, com);
        float before = support.margin(com[0], com[1]);
        centreOfMass(candidatePose, com);
        float after = support.margin(com[0], com[1]);
        return after >= floor || after >= before - EPSILON ? FEASIBLE : INFEASIBLE;
    }

    /**
     * Whether leg i may put its foot at (x, y, z) in the body frame: reachable and clear of both
     * neighbours at their current positions
     */
    private boolean isFootAllowedBy(int i, float x, float y, float z, boolean neighbours) {
        if (neighbours) {
            return isFootAllowed(i, x, y, z);
        }
        return reach.isStanceFoot(i, x, y, z, poseTilt);
    }

    boolean isFootAllowed(int i, float x, float y, float z) {
        // a foothold: where the knee would be straighter than minStanceKnee the leg would be due at once
        if (!reach.inBody(i, x, y, z, poseTilt) || angles.tibia < config.minStanceKnee) {
            return false;
        }
        int next = nextLeg(i);
        int previous = previousLeg(i);
        return isClearOf(i, x, y, z, next, footBody[next]) && isClearOf(i, x, y, z, previous, footBody[previous]);
    }

    /**
     * Legs are numbered around the body: the neighbours of leg i are the next legs either way that are not RAISED
     * (out of the gait) - i + 1 and i - 1 on six legs
     */
    int nextLeg(int i) {
        int j = (i + 1) % legCount;
        while (phase[j] == Phase.RAISED && j != i) {
            j = (j + 1) % legCount;
        }
        return j;
    }

    int previousLeg(int i) {
        int j = (i + legCount - 1) % legCount;
        while (phase[j] == Phase.RAISED && j != i) {
            j = (j + legCount - 1) % legCount;
        }
        return j;
    }

    int neighbour(int i, int k) {
        return k > 0 ? nextLeg(i) : previousLeg(i);
    }

    boolean isClearOf(int i, float x, float y, float z, int j, float[] footJ) {
        return reach.legDistance(i, x, y, z, j, footJ[0], footJ[1], footJ[2], poseTilt) >= config.legClearance;
    }

    // ---------------------------------------------------------------- swing

    /**
     * Dance: the body height moves towards its base + heightBobWanted at heightBobSpeed, as far as feasible - only
     * standing still (otherwise back to the base). The neutral points stay those of the base height (no stepping).
     */
    /** @return moveHeight's: cut short */
    private boolean moveHeightBob(float dt) {
        float wanted = postures.posture == Posture.STANDING && !isMovingCommanded() ? heightBobWanted : 0;
        float step = approach(heightBob, wanted, config.heightBobSpeed * dt) - heightBob;
        float before = pose.z;
        boolean limited = moveHeight(step);
        heightBob += pose.z - before;
        if (Math.abs(heightBob) < EPSILON && wanted == 0) {
            heightBob = 0;
        }
        return limited;
    }

    /**
     * Dance: turn the joints of raised leg i from the raised pose (rad: coxa counter-clockwise, femur down, tibia
     * bent more) - followed at raisedOffsetSpeed, within the servo travel, only while standing on four legs
     */
    public void setRaisedOffset(int i, float coxa, float femur, float tibia) {
        raised.setOffset(i, coxa, femur, tibia);
    }

    /** Dance: the body this far above (+) / below its height, mm - followed standing still, as far as reachable */
    public void setHeightBob(float dz) {
        heightBobWanted = dz;
    }

    public float getHeightBob() {
        return heightBob;
    }

    static float clamp(float value, float min, float max) {
        return Math.max(min, Math.min(max, value));
    }

    boolean hasRaisedLegs() {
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
    void shiftBodyTowardsSupportWithout(int lifted, float dt) {
        if (hasRaisedLegs()) {
            crawl.swayFor(lifted, dt);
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
     * The body velocity the planner follows (the command after the governor and the acceleration limits): mm/s along
     * body X / Y, rad/s counter-clockwise; the height rate, mm/s
     */
    public float getCommandVx() {
        return commandVx;
    }

    public float getCommandVy() {
        return commandVy;
    }

    public float getCommandYawRate() {
        return commandYawRate;
    }

    public float getHeightSpeed() {
        return heightSpeed;
    }

    /**
     * On four legs: the leg the crawl lifts next (-1: none, not on four legs) - its support triangle is the other
     * three feet (a leg in the air: where it lands). For the simulator's floor overlay.
     */
    public int getCrawlNext() {
        return crawl.isActive() ? crawl.nextLeg() : -1;
    }

    /**
     * Move the body by (dx, dy) (world frame) at BODY_SHIFT_SPEED (on four legs quadShiftSpeed), as far as feasible
     *
     * @return false if it could not move at all
     */
    boolean shiftBody(float dx, float dy, float dt) {
        float distance = (float) Math.sqrt(dx * dx + dy * dy);
        if (distance < EPSILON) {
            return true;
        }
        float step = Math.min(distance, (hasRaisedLegs() ? config.quadShiftSpeed : BODY_SHIFT_SPEED) * dt);
        dx *= step / distance;
        dy *= step / distance;
        SupportPolygon support = stability.support();
        float lo = 0, hi = 1;
        candidate.set(pose.x + dx, pose.y + dy, pose.z, pose.yaw, pose.roll, pose.pitch);
        if (!isFeasible(candidate, support)) {
            for (int k = 0; k < SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                candidate.set(pose.x + dx * mid, pose.y + dy * mid, pose.z, pose.yaw, pose.roll, pose.pitch);
                if (isFeasible(candidate, support)) {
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

    /** Horizontal distance of leg i's foot from its neutral point (body frame), mm */
    float neutralOffset(int i) {
        neutralPoint(i, point2);
        float dx = footBody[i][0] - point2[0];
        float dy = footBody[i][1] - point2[1];
        return (float) Math.sqrt(dx * dx + dy * dy);
    }

    /** timeToLimit, except the leg that blocks levelling (tiltBlockingLeg): 0 - it is due at once */
    float urgency(int i) {
        return i == tiltBlockingLeg ? 0 : timeToLimit(i);
    }

    /**
     * How long until stance leg i runs out of room at the commanded velocity, s: out of reach, or too
     * close to a neighbour. Simulates the body moving ahead - neighbours move too, differently when
     * the body rotates, so their clearance can't be judged from the current positions alone.
     * Any time beyond liftAheadTime means the same to liftLegs (not lifted now) - infinity is returned
     * as soon as that is certain, the rest of the look-ahead would only cost time (on the ESP32).
     */
    float timeToLimit(int i) {
        if (!isLegFeasibleAt(i, pose)) {
            return 0;
        }
        float liftAhead = lifts.liftAheadFor(i);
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
        if (ox * ox + oy * oy > config.comfortRadius * config.comfortRadius) {
            return false;
        }
        if (!poseTilt.level) {
            // the feet in the body frame once (as legDistance would, for each neighbour: the firmware reuses the
            // IK of the reach check for leg i's segment)
            Tilt t = poseTilt;
            Frames.levelToBody(t.cr, t.sr, t.cp, t.sp, footI[0], footI[1], footI[2], bodyI);
            Frames.bodyToLeg(legs[i], bodyI[0], bodyI[1], bodyI[2], point);
            if (!reach.inRealLeg(i, point[0], point[1], point[2]) || angles.tibia < config.minStanceKnee) {
                return false;
            }
            for (int k = -1; k <= 1; k += 2) {
                int j = neighbour(i, k);
                footAt(j, at, footNeighbour);
                Frames.levelToBody(t.cr, t.sr, t.cp, t.sp, footNeighbour[0], footNeighbour[1], footNeighbour[2], footNeighbour);
                if (clearance.distance(legs[i], bodyI[0], bodyI[1], bodyI[2],
                        legs[j], footNeighbour[0], footNeighbour[1], footNeighbour[2]) < config.legClearance) {
                    return false;
                }
            }
            return true;
        }
        Frames.bodyToLeg(legs[i], footI[0], footI[1], footI[2], point);
        if (!reach.inLeg(i, point[0], point[1], point[2], poseTilt) || angles.tibia < config.minStanceKnee) {
            return false;
        }
        for (int k = -1; k <= 1; k += 2) {
            int j = neighbour(i, k);
            footAt(j, at, footNeighbour);
            if (reach.legDistance(i, footI, j, footNeighbour, poseTilt) < config.legClearance) {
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

    /** Velocity of a stance foot at (x, y) in the body frame: opposite to the body's own motion there (each component needs one coordinate) */
    float footVelocityX(float x, float y) {
        return -(commandVx - commandYawRate * y);
    }

    float footVelocityY(float x, float y) {
        return -(commandVy + commandYawRate * x);
    }

    /**
     * Distance along a horizontal ray (body frame) from an allowed point to the edge of leg i's reach
     * or to a collision with a neighbour. -1 if the start point itself is not allowed.
     */
    float reachAlongRay(int i, float x, float y, float z, float dx, float dy) {
        return reachAlongRay(i, x, y, z, dx, dy, true);
    }

    /** @param neighbours also stop at a neighbour's foot (where it is now); false: the reach alone */
    float reachAlongRay(int i, float x, float y, float z, float dx, float dy, boolean neighbours) {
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

    /** Neutral foot point of leg i on the ground (level body frame) - see NeutralPoints */
    void neutralPoint(int i, float[] out) {
        neutral.point(i, out);
    }

    // ---------------------------------------------------------------- stability

    // ---------------------------------------------------------------- output

    private void updateFeet() {
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                raised.foot(i, footBody[i], footLeg[i]);
            } else {
                if (phase[i] == Phase.STANCE) {
                    float[] foot = footWorld[i];
                    Frames.worldToLevel(pose, foot[0], foot[1], foot[2], footBody[i]);
                } else {
                    swingLegs.position(i, footBody[i]);
                }
                Frames.bodyToLeg(legs[i], footBody[i][0], footBody[i][1], footBody[i][2], footLeg[i]);
                reach.levelLegToLeg(i, footLeg[i][0], footLeg[i][1], footLeg[i][2], footLeg[i], poseTilt);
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

    /** Servo travel of leg i (planner joint angles) */
    public JointLimits getLimits(int i) {
        return limits[i];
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

    /**
     * Leg i's neutral point (level body frame, mm) as last computed - the parity trace compares it with the firmware's -
     * do not modify
     */
    public float[] getNeutralPoint(int i) {
        return neutral.get(i);
    }

    /** Landing point of swing leg i in the level body frame (z = ground) - do not modify */
    public float[] getSwingTarget(int i) {
        return swings[i].target;
    }

    /**
     * Highest foot lift the servos allow at every leg's neutral point at the current height, mm (at most
     * MAX_STEP_SEARCH) - higher steps are cut there anyway (see SwingLegs.position). For a remote's slider.
     */
    public float maxStepHeight() {
        float result = MAX_STEP_SEARCH;
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.RAISED) {
                continue;
            }
            neutralPoint(i, point2);
            Frames.bodyToLeg(legs[i], point2[0], point2[1], point2[2], footI);
            if (reach.inLeg(i, footI[0], footI[1], footI[2] + result, poseTilt)) {
                continue;
            }
            float lo = 0, hi = result;
            for (int k = 0; k < SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                if (reach.inLeg(i, footI[0], footI[1], footI[2] + mid, poseTilt)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            result = lo;
        }
        return result;
    }

    /** 1 = moving at the commanded speed, 0 = blocked by a leg's range of motion */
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
        if (angle > config.maxTilt) {
            roll *= config.maxTilt / angle;
            pitch *= config.maxTilt / angle;
        }
        tiltRoll = roll;
        tiltPitch = pitch;
        return this;
    }

    /**
     * The floor's slope relative to gravity (rad, as BodyPose: roll > 0 = the right side down, pitch > 0 = the front
     * up; from the IMU - the robot's firmware). The stability checks then take the centre of mass where gravity puts it
     * on the floor: the body origin moved downhill by its height x tan(slope) - 14 mm at 80 mm on a 10 deg slope. 0, 0
     * (the default) = a level floor.
     */
    public GaitPlanner setFloorSlope(float roll, float pitch) {
        if (roll == 0 && pitch == 0) {
            slopeX = slopeY = 0;
        } else {
            // gravity's up in the floor frame: (-sin r cos p, sin p, cos r cos p); the line down from the centre of
            // mass (height z along the floor's normal) meets the floor at -z * (up x, up y) / up z
            slopeX = (float) (Math.sin(roll) / Math.cos(roll));
            slopeY = (float) (-Math.sin(pitch) / (Math.cos(pitch) * Math.cos(roll)));
        }
        return this;
    }

    /**
     * With legs raised (four legs): each leg's mass taken at the middle of its mount and its foot - the mounts sum to 0
     * and the six legs stance is symmetric, so the centre of mass is legMassShare x half the sum of the feet. The front
     * legs up and forward put it ahead of the body origin: the crawl's lifts tipped the robot towards the lifted corner
     * (00072, 2026-10-26). Taken for the nominal stance (NeutralPoints.centreQuadruped: the raised legs held, the four
     * feet centred under it) - a constant while walking: from the feet now it moved with every swing, which the crawl's
     * plan (the body still while a leg swings) did not foresee
     */
    private void updateComOffset() {
        if (config.legMassShare == 0 || !hasRaisedLegs() || !postures.quad) {
            comOffsetX = comOffsetY = 0;
            return;
        }
        neutralPoint(0, comScratch);   // the points (and the offset) for the body's height now
        comOffsetX = neutral.quadComX;
        comOffsetY = neutral.quadComY;
    }

    /** The centre of mass's offset from the body origin, level body frame, mm (x, y) - into out (the simulator draws it) */
    public void getComOffset(float[] out) {
        out[0] = comOffsetX;
        out[1] = comOffsetY;
    }

    /**
     * The centre of mass of a body at `p` (its origin + the legs' offset, updateComOffset) projected along gravity onto
     * the floor (setFloorSlope), world frame - into out
     */
    void centreOfMass(BodyPose p, float[] out) {
        if (slopeX == 0 && slopeY == 0 && comOffsetX == 0 && comOffsetY == 0) {
            out[0] = p.x;
            out[1] = p.y;
            return;
        }
        float dx = p.z * slopeX + comOffsetX, dy = p.z * slopeY + comOffsetY;
        float cos = (float) Math.cos(p.yaw), sin = (float) Math.sin(p.yaw);
        out[0] = p.x + dx * cos - dy * sin;
        out[1] = p.y + dx * sin + dy * cos;
    }

    /** @param governorK stance time at least this many swings (0 = no governor) */
    public GaitPlanner setGovernorK(float governorK) {
        config.governorK = governorK;
        governor.restart();
        return this;
    }

    /** Distance of the centre of mass from the edge of the support polygon, mm (negative = falling) */
    public float getStabilityMargin() {
        return stabilityMargin;
    }

    /** Support polygon of the last stability evaluation (world frame) */
    public SupportPolygon getSupportPolygon() {
        return stability.support();
    }

    /** Top view distance between leg i and the next leg (i + 1 on six legs), mm; infinite for a RAISED leg */
    public float getNeighbourDistance(int i) {
        if (phase[i] == Phase.RAISED) {
            return Float.POSITIVE_INFINITY;
        }
        int j = nextLeg(i);
        return reach.legDistance(i, footBody[i], j, footBody[j], poseTilt);
    }

    public float getMinStabilityMargin() {
        return stability.required();
    }

    /** The tuning - see GaitConfig */
    public GaitConfig getConfig() {
        return config;
    }
}
