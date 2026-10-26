#include "gaitPlanner.h"
#include "gaitProfile.h"
#include "frames.h"
#include <float.h>

namespace Gait {

    const int GaitPlanner::SEARCH_ITERATIONS;
    /** Longest distance searched along a ray when looking for the edge of a leg's reach, mm */
    static const float RAY_LENGTH = 150;
    static const float MIN_BODY_HEIGHT = 5;
    constexpr float GaitPlanner::EPSILON;
    /** Look-ahead of the time to limit, s - beyond liftAheadTime the exact value does not matter */
    static const float URGENCY_HORIZON = 1.5f;
    /** Step of that look-ahead, s (marching: a foot path can leave the reachable area and come back) */
    static const float URGENCY_STEP = 0.1f;
    /** Bisection steps of timeToLimit: 3 ms is plenty to order the legs (more steps cost the ESP32 its slowest ticks) */
    static const int URGENCY_SEARCH_ITERATIONS = 5;
    /** Speed of the automatic body shift towards the remaining feet before a leg can be lifted, mm/s */
    static const float BODY_SHIFT_SPEED = 20;
    /** maxStepHeight searches up to this, mm */
    static const float MAX_STEP_SEARCH = 60;
    /**
     * A stance foot goes at most this far beyond comfortRadius from its neutral point - further the body
     * waits, mm (before: dragged to ~95 mm at 160 mm/s and 80 mm body height, where neither the leg could
     * find a foothold nor its neighbour lift)
     */
    static const float STANCE_OFFSET_MARGIN = 10;
    constexpr float GaitPlanner::BLOCKED_SCALE;
    /** Below this rotation (rad) a body move is a straight line - the arc formula would divide by ~0 */
    static const float ARC_MIN_TURN = 1e-4f;
    /** How fast the body tilts, rad/s */
    static const float TILT_RATE = (float)(45 * M_PI / 180);
    /** Bisection steps of a tilt step blocked by the reach: 1/64 of a step is enough (12 made slow ticks on the ESP32) */
    static const int TILT_SEARCH_ITERATIONS = 6;
    constexpr float GaitPlanner::SAME_TILT;
    /** A leg that blocks levelling steps only if its neutral point is at least this far, mm */
    static const float SETTLE_MIN_OFFSET = 2;



    GaitPlanner::GaitPlanner(const LegKinematics& kinematics, const LegMount* legs, const JointLimits* limits, int legCount)
        : governor(*this, config), kinematics(kinematics), legs(legs), limits(limits),
          legCount(legCount > MAX_LEGS ? MAX_LEGS : legCount), swingLegs(*this, config, kinematics, legs, this->legCount),
          raiseMask(frontLegs(legs, this->legCount)),
          neutral(*this, config, legs, this->legCount, raiseMask), postures(*this, config),
          raised(*this, config, kinematics, legs, limits, this->legCount, raiseMask),
          stability(*this, config, this->legCount), lifts(*this, config, this->legCount), crawl(*this, config, this->legCount),
          settler(*this, config, this->legCount), clearance(kinematics), reach(kinematics, legs, limits, config, clearance){
        for(int i = 0; i < MAX_LEGS; i++){
            phase[i] = STANCE;
            jointNow[i][0] = jointNow[i][1] = jointNow[i][2] = 0;
            for(int k = 0; k < 3; k++){
                footWorld[i][k] = footBody[i][k] = footLeg[i][k] = 0;
            }
        }
    }

    /** The legs the quadruped mode raises: the front pair (the largest mount y) */
    int GaitPlanner::frontLegs(const LegMount* legs, int legCount){
        float front = -FLT_MAX;
        for(int i = 0; i < legCount; i++){
            front = GaitMath::maxf(front, legs[i].y);
        }
        int mask = 0;
        for(int i = 0; i < legCount; i++){
            if(legs[i].y == front){
                mask |= 1 << i;
            }
        }
        return mask;
    }

    bool GaitPlanner::reset(float bodyHeight){
        // the only step that can fail first: nothing is changed then
        if(!neutral.prepareWalking(bodyHeight)){
            return false;
        }
        postures.reset();
        crawl.reset();
        heightBob = heightBobWanted = 0;
        raised.reset();
        bodyShiftX = bodyShiftY = 0;
        heightSpeed = 0;
        pose.set(0, 0, bodyHeight, 0);
        poseTilt.set(0, 0);
        tiltRoll = tiltPitch = 0;
        slopeX = slopeY = 0;
        tiltBlockingLeg = -1;
        for(int i = 0; i < legCount; i++){
            neutralPoint(i, point);
            Frames::levelToWorld(pose, point[0], point[1], point[2], footWorld[i]);
            phase[i] = STANCE;
            swings[i].liftBehind = 0;
            swings[i].rest = 0;
        }
        commandVx = commandVy = commandYawRate = 0;
        idleTime = 0;
        speedScale = 1;
        updateFeet();
        stabilityMargin = stability.margin();
        return true;
    }

    bool GaitPlanner::resetResting(){
        if(!reset(config.restHeight - config.restFootLift)){
            return false;
        }
        postures.resting();
        if(!neutral.recompute()){
            reset(config.restHeight - config.restFootLift);
            return false;
        }
        for(int i = 0; i < legCount; i++){
            neutralPoint(i, point);
            Frames::levelToWorld(pose, point[0], point[1], point[2], footWorld[i]);
        }
        updateFeet();
        stabilityMargin = stability.margin();
        return true;
    }

    /** The wanted tilt's roll or pitch, scaled down on four legs while walking to quadWalkTilt as a whole (see GaitPlanner.java) */
    float GaitPlanner::walkingTilt(float angle){
        if(!crawl.isActive() || !isMovingCommanded()){
            return angle;
        }
        float whole = (float)GaitMath::sqrt(tiltRoll * tiltRoll + tiltPitch * tiltPitch);
        return whole > config.quadWalkTilt ? angle * config.quadWalkTilt / whole : angle;
    }

    void GaitPlanner::tick(float dt, float vx, float vy, float vz, float yawRate){
        GAIT_PROFILE_SCOPE(TICK);
        lastDt = dt;
        updateComOffset();
        bool standing = postures.posture == STANDING;
        // the tilt first (it has priority), walking takes the reach left; the posture
        // transitions level the body first
        tilt(dt, standing ? walkingTilt(tiltRoll) : 0, standing ? walkingTilt(tiltPitch) : 0);
        bool crawling = crawl.isActive();
        if(standing && !crawling){
            governorScale = governor.scale(vx, vy, yawRate);
            vx *= governorScale;
            vy *= governorScale;
            yawRate *= governorScale;
        }else{
            governorScale = 1;
        }
        accelerate(dt, standing ? vx : 0, standing ? vy : 0, standing ? yawRate : 0);
        heightSpeed = approach(heightSpeed, standing ? vz : postures.speed(),
                               (standing ? config.maxHeightAcceleration : config.postureHeightAcceleration) * dt);

        heightLimited = heightSpeed != 0 && moveHeight(dt * heightSpeed);
        if(heightBob != 0 || heightBobWanted != 0){
            heightLimited |= moveHeightBob(dt);
        }
        // on four legs the crawl moves the body (shifts between its steps) and the legs, standing still too
        if(crawling){
            crawl.moveBody(dt);
        }else{
            crawl.inactive();
            moveBody(dt);
        }
        swingLegs.advance(dt);
        raised.advance(dt);
        if(isMovingCommanded()){
            idleTime = 0;
            bodyShiftX = bodyShiftY = 0;
            if(crawling){
                crawl.step();
            }else if(!hasRaisedLegs()){
                lifts.liftLegs(dt);
            }
        }else{
            idleTime += dt;
            if(crawling){
                crawl.step();
            }else if(postures.shouldSettle()){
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
    void GaitPlanner::tilt(float dt, float roll, float pitch){
        GAIT_PROFILE_SCOPE(TILT);
        if(pose.roll == roll && pose.pitch == pitch){
            tiltBlockingLeg = -1;
            return;
        }
        // straight towards the target (both angles together), at most TILT_RATE
        float step = TILT_RATE * dt;
        float dr = roll - pose.roll, dp = pitch - pose.pitch;
        float distance = (float)GaitMath::sqrt(dr * dr + dp * dp);
        float nextRoll = roll, nextPitch = pitch;
        if(distance > step){
            nextRoll = pose.roll + dr * step / distance;
            nextPitch = pose.pitch + dp * step / distance;
        }
        const SupportPolygon& support = stability.support();
        tiltBlockingLeg = -1;
        int verdict = tiltFeasibility(nextRoll, nextPitch, support);
        if(verdict != FEASIBLE){
            if(roll == 0 && pitch == 0 && verdict >= 0 && neutralOffset(verdict) > SETTLE_MIN_OFFSET){
                tiltBlockingLeg = verdict;
            }
            // beyond the reach: towards the furthest feasible tilt on the way from level to the candidate - the
            // body slides along the edge of its reach towards the target (a step towards a target beyond it would
            // find nothing feasible and the body would stick)
            float lo = 0, hi = 1;
            for(int i = 0; i < TILT_SEARCH_ITERATIONS; i++){
                float mid = (lo + hi) / 2;
                if(isTiltFeasible(nextRoll * mid, nextPitch * mid, support)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            // at most a step from here, and only as far as feasible on the way (the way from level is not
            // always feasible now: the feet may have stepped while the body was tilted)
            float aimRoll = nextRoll * lo, aimPitch = nextPitch * lo;
            dr = aimRoll - pose.roll;
            dp = aimPitch - pose.pitch;
            distance = (float)GaitMath::sqrt(dr * dr + dp * dp);
            if(distance > step){
                dr *= step / distance;
                dp *= step / distance;
            }
            lo = 0;
            hi = 1;
            if(!isTiltFeasible(pose.roll + dr, pose.pitch + dp, support)){
                for(int i = 0; i < TILT_SEARCH_ITERATIONS; i++){
                    float mid = (lo + hi) / 2;
                    if(isTiltFeasible(pose.roll + dr * mid, pose.pitch + dp * mid, support)){
                        lo = mid;
                    }else{
                        hi = mid;
                    }
                }
            }else{
                lo = 1;
            }
            nextRoll = pose.roll + dr * lo;
            nextPitch = pose.pitch + dp * lo;
        }
        pose.roll = nextRoll;
        pose.pitch = nextPitch;
        poseTilt.set(pose.roll, pose.pitch);
    }

    bool GaitPlanner::isTiltFeasible(float roll, float pitch, const SupportPolygon& support){
        return tiltFeasibility(roll, pitch, support) == FEASIBLE;
    }

    int GaitPlanner::tiltFeasibility(float roll, float pitch, const SupportPolygon& support){
        candidate = pose;
        candidate.roll = roll;
        candidate.pitch = pitch;
        return feasibility(candidate, support, -1);
    }

    GaitPlanner& GaitPlanner::setBodyTilt(float roll, float pitch){
        float angle = (float)GaitMath::sqrt(roll * roll + pitch * pitch);
        if(angle > config.maxTilt){
            roll *= config.maxTilt / angle;
            pitch *= config.maxTilt / angle;
        }
        tiltRoll = roll;
        tiltPitch = pitch;
        return *this;
    }

    GaitPlanner& GaitPlanner::setFloorSlope(float roll, float pitch){
        if(roll == 0 && pitch == 0){
            slopeX = slopeY = 0;
        }else{
            // gravity's up in the floor frame: (-sin r cos p, sin p, cos r cos p); the line down from the centre of
            // mass (height z along the floor's normal) meets the floor at -z * (up x, up y) / up z
            slopeX = (float)(GaitMath::sin(roll) / GaitMath::cos(roll));
            slopeY = (float)(-GaitMath::sin(pitch) / (GaitMath::cos(pitch) * GaitMath::cos(roll)));
        }
        return *this;
    }

    void GaitPlanner::updateComOffset(){
        if(config.legMassShare == 0 || !hasRaisedLegs() || !postures.quad){
            comOffsetX = comOffsetY = 0;
            return;
        }
        neutralPoint(0, comScratch);   // the points (and the offset) for the body's height now
        comOffsetX = neutral.quadComX;
        comOffsetY = neutral.quadComY;
    }

    void GaitPlanner::centreOfMass(const BodyPose& p, float* out) const {
        if(slopeX == 0 && slopeY == 0 && comOffsetX == 0 && comOffsetY == 0){
            out[0] = p.x;
            out[1] = p.y;
            return;
        }
        float dx = p.z * slopeX + comOffsetX, dy = p.z * slopeY + comOffsetY;
        float c, s;
        p.toWorldTrig(c, s);
        out[0] = p.x + dx * c - dy * s;
        out[1] = p.y + dx * s + dy * c;
    }

    void GaitPlanner::accelerate(float dt, float vx, float vy, float yawRate){
        float dx = vx - commandVx, dy = vy - commandVy;
        float change = (float)GaitMath::sqrt(dx * dx + dy * dy);
        float limit = config.maxAcceleration * dt;
        if(change <= limit){
            commandVx = vx;
            commandVy = vy;
        }else{
            commandVx += dx * limit / change;
            commandVy += dy * limit / change;
        }
        commandYawRate = approach(commandYawRate, yawRate, config.maxYawAcceleration * dt);
    }

    float GaitPlanner::approach(float value, float target, float step){
        if(fabsf(target - value) <= step){
            return target;
        }
        return value + (target > value ? step : -step);
    }

    bool GaitPlanner::isMovingCommanded() const {
        return commandVx != 0 || commandVy != 0 || commandYawRate != 0;
    }

    // ---------------------------------------------------------------- body motion

    void GaitPlanner::moveBody(float dt){
        GAIT_PROFILE_SCOPE(MOVE_BODY);
        if(!isMovingCommanded()){
            speedScale = 1;
            return;
        }
        const SupportPolygon& support = stability.support();
        float scale = 1;
        if(!isFeasible(stepPose(dt, 1), support)){
            // Bisection: lo is always feasible (current pose), hi never is
            float lo = 0, hi = 1;
            for(int i = 0; i < SEARCH_ITERATIONS; i++){
                float mid = (lo + hi) / 2;
                if(isFeasible(stepPose(dt, mid), support)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            scale = lo;
        }
        speedScale = scale;
        if(scale > 0){
            pose = stepPose(dt, scale);
        }
    }

    bool GaitPlanner::moveHeight(float dz){
        GAIT_PROFILE_SCOPE(HEIGHT);
        float top = postures.quad ? GaitMath::minf(config.maxBodyHeight, config.quadMaxHeight) : config.maxBodyHeight;
        if(dz > 0 && pose.z + dz > top){
            dz = GaitMath::maxf(0, top - pose.z);
        }
        if(postures.quad && dz < 0 && pose.z + dz < config.quadMinHeight){
            dz = GaitMath::minf(0, config.quadMinHeight - pose.z);
        }
        const SupportPolygon& support = stability.support();
        float lo = 0, hi = 1;
        candidate = pose;
        candidate.z = GaitMath::maxf(MIN_BODY_HEIGHT, pose.z + dz);
        bool limited = !isFeasible(candidate, support);
        if(limited){
            for(int i = 0; i < SEARCH_ITERATIONS; i++){
                float mid = (lo + hi) / 2;
                candidate = pose;
                candidate.z = GaitMath::maxf(MIN_BODY_HEIGHT, pose.z + dz * mid);
                if(isFeasible(candidate, support)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            candidate = pose;
            candidate.z = GaitMath::maxf(MIN_BODY_HEIGHT, pose.z + dz * lo);
        }
        pose.z = candidate.z;
        return limited;
    }

    /** Pose after moving for dt with the commanded velocity scaled by scale, written to the shared candidate */
    const BodyPose& GaitPlanner::stepPose(float dt, float scale){
        float c, s;
        pose.toWorldTrig(c, s);
        float dx = commandVx * scale * dt;
        float dy = commandVy * scale * dt;
        float turn = commandYawRate * scale * dt;
        if(fabsf(turn) > ARC_MIN_TURN){
            // constant velocity in the body frame while it turns: an arc
            float sinTurn = (float)GaitMath::sin(turn) / turn;
            float versTurn = (1 - (float)GaitMath::cos(turn)) / turn;
            float ax = dx * sinTurn - dy * versTurn;
            float ay = dx * versTurn + dy * sinTurn;
            dx = ax;
            dy = ay;
        }
        return candidate.set(
            pose.x + dx * c - dy * s,
            pose.y + dx * s + dy * c,
            pose.z,
            pose.yaw + turn,
            pose.roll,
            pose.pitch);
    }

    /**
     * Stance feet and landing points of swing legs must stay reachable (swing feet move with the body,
     * only a height change moves their landing point) and neighbouring legs must keep their clearance -
     * or at least not get any closer if they already are too close.
     */
    bool GaitPlanner::isFeasible(const BodyPose& candidatePose, const SupportPolygon& support){
        return feasibility(candidatePose, support, -1) == FEASIBLE;
    }

    bool GaitPlanner::isFeasibleLifting(const BodyPose& candidatePose, const SupportPolygon& support, int lifted){
        return feasibility(candidatePose, support, lifted) == FEASIBLE;
    }

    int GaitPlanner::feasibility(const BodyPose& candidatePose, const SupportPolygon& support, int lifted){
        candidateTilt.set(candidatePose.roll, candidatePose.pitch);
        return feasibilityTilted(candidatePose, support, lifted);
    }

    /** feasibility, candidateTilt set */
    int GaitPlanner::feasibilityTilted(const BodyPose& candidatePose, const SupportPolygon& support, int lifted){
        GAIT_PROFILE_SCOPE(FEASIBILITY);
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                continue;   // its joints don't follow the body
            }
            if(phase[i] != STANCE){
                GaitMath::copy3(footBody[i], candidateFoot[i]);
                // The landing point is on the floor - a height change moves it in the body frame
                Frames::bodyToLeg(legs[i], swings[i].target[0], swings[i].target[1], -candidatePose.z, point);
                if(!reach.inLeg(i, point[0], point[1], point[2], candidateTilt)){
                    return INFEASIBLE;
                }
                // a tilt turns the body under the swing foot (it stays put in the level frame): the foot and the
                // swing's start (its joint space fallback, see swingPosition) must stay reachable
                if(candidateTilt.roll != poseTilt.roll || candidateTilt.pitch != poseTilt.pitch){
                    if(!reach.inBody(i, footBody[i][0], footBody[i][1], footBody[i][2], candidateTilt)
                            || !reach.inBody(i, swings[i].start[0], swings[i].start[1], swings[i].start[2], candidateTilt)){
                        return INFEASIBLE;
                    }
                }
                // its top view segment for the clearance below (each leg's once, not twice per pair)
                const float* f = candidateFoot[i];
                if(!candidateTilt.level){
                    const Tilt& t = candidateTilt;
                    Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, f[0], f[1], f[2], bodyI);
                    f = bodyI;
                }
                clearance.segmentEndOf(legs[i], f[0], f[1], f[2], candidateEnd[i]);
                continue;
            }
            const float* foot = footWorld[i];
            Frames::worldToLevel(candidatePose, foot[0], foot[1], foot[2], candidateFoot[i]);
            const float* bodyFoot = candidateFoot[i];
            if(!candidateTilt.level){
                // through the body frame - as legDistance does (the Java code does the same)
                const Tilt& t = candidateTilt;
                Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, bodyFoot[0], bodyFoot[1], bodyFoot[2], bodyI);
                bodyFoot = bodyI;
            }
            Frames::bodyToLeg(legs[i], bodyFoot[0], bodyFoot[1], bodyFoot[2], point);
            if(!reach.inRealLeg(i, point[0], point[1], point[2])){
                return i;
            }
            // its top view segment for the clearance below, from this IK (= legDistance's)
            clearance.segmentEndAt(legs[i], bodyFoot[0], bodyFoot[1], point, &angles, candidateEnd[i]);
            // the joints of a stance leg follow the body - no faster than the servos can (angles: from the IK above)
            if(config.maxJointSpeed > 0 && lastDt > 0){
                float step = config.maxJointSpeed * lastDt;
                if(fabsf(angles.coxa - jointNow[i][0]) > step || fabsf(angles.femur - jointNow[i][1]) > step
                        || fabsf(angles.tibia - jointNow[i][2]) > step){
                    return i;
                }
            }
            // the knee no straighter than minStanceKnee (angles: still from the IK above)
            if(angles.tibia < config.minStanceKnee && angles.tibia < jointNow[i][2]){
                return i;
            }
            // (after the joint checks: neutralPoint may recompute and overwrite `angles`)
            // the body waits for a leg that can't step instead of dragging it to the edge of its reach
            if(i == lifted){
                continue;
            }
            neutralPoint(i, point2);
            float ax = candidateFoot[i][0] - point2[0], ay = candidateFoot[i][1] - point2[1];
            float after = ax * ax + ay * ay;
            float stanceLimit = config.comfortRadius + STANCE_OFFSET_MARGIN;
            if(after > stanceLimit * stanceLimit){
                float bx = footBody[i][0] - point2[0], by = footBody[i][1] - point2[1];
                if(after > bx * bx + by * by){
                    return i;
                }
            }
        }
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                continue;
            }
            int j = nextLeg(i);
            float after = LegClearance::distanceBetweenEnds(legs[i], candidateEnd[i], legs[j], candidateEnd[j]);
            if(after < config.legClearance && after < reach.legDistance(i, footBody[i], j, footBody[j], poseTilt) - EPSILON){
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

    /** Leg i may put its foot at (x, y, z) in the body frame: reachable and clear of both neighbours now */
    bool GaitPlanner::isFootAllowedBy(int i, float x, float y, float z, bool neighbours){
        GAIT_PROFILE_SCOPE(FOOT_ALLOWED);
        if(neighbours){
            return isFootAllowed(i, x, y, z);
        }
        return reach.isStanceFoot(i, x, y, z, poseTilt);
    }

    bool GaitPlanner::isFootAllowed(int i, float x, float y, float z){
        // a foothold: where the knee would be straighter than minStanceKnee the leg would be due at once
        if(!reach.inBody(i, x, y, z, poseTilt) || angles.tibia < config.minStanceKnee){
            return false;
        }
        int next = nextLeg(i);
        int previous = previousLeg(i);
        return isClearOf(i, x, y, z, next, footBody[next]) && isClearOf(i, x, y, z, previous, footBody[previous]);
    }

    int GaitPlanner::nextLeg(int i) const {
        int j = (i + 1) % legCount;
        while(phase[j] == RAISED && j != i){
            j = (j + 1) % legCount;
        }
        return j;
    }

    int GaitPlanner::previousLeg(int i) const {
        int j = (i + legCount - 1) % legCount;
        while(phase[j] == RAISED && j != i){
            j = (j + legCount - 1) % legCount;
        }
        return j;
    }

    bool GaitPlanner::isClearOf(int i, float x, float y, float z, int j, const float* footJ){
        GAIT_PROFILE_SCOPE(CLEAR_OF);
        return reach.legDistance(i, x, y, z, j, footJ[0], footJ[1], footJ[2], poseTilt) >= config.legClearance;
    }

    // ---------------------------------------------------------------- swing

    // ---------------------------------------------------------------- raised legs

    /**
     * Dance: the body height moves towards its base + heightBobWanted at heightBobSpeed, as far as feasible - only
     * standing still (otherwise back to the base). The neutral points stay those of the base height (no stepping).
     */
    bool GaitPlanner::moveHeightBob(float dt){
        GAIT_PROFILE_SCOPE(HEIGHT);
        float wanted = postures.posture == STANDING && !isMovingCommanded() ? heightBobWanted : 0;
        float step = approach(heightBob, wanted, config.heightBobSpeed * dt) - heightBob;
        float before = pose.z;
        bool limited = moveHeight(step);
        heightBob += pose.z - before;
        if(fabsf(heightBob) < EPSILON && wanted == 0){
            heightBob = 0;
        }
        return limited;
    }

    bool GaitPlanner::hasRaisedLegs() const {
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                return true;
            }
        }
        return false;
    }

    /** Move the body towards the centre of the feet that would remain on the ground, so `lifted` can be lifted */
    void GaitPlanner::shiftBodyTowardsSupportWithout(int lifted, float dt){
        if(hasRaisedLegs()){
            crawl.swayFor(lifted, dt);
            return;
        }
        float cx = 0, cy = 0;
        int n = 0;
        for(int i = 0; i < legCount; i++){
            if(i != lifted && phase[i] == STANCE){
                cx += footWorld[i][0];
                cy += footWorld[i][1];
                n++;
            }
        }
        if(n < 3){
            return;
        }
        shiftBody(cx / n - pose.x, cy / n - pose.y, dt);
    }

    /**
     * Move the body by (dx, dy) (world frame) at BODY_SHIFT_SPEED (on four legs quadShiftSpeed), as far as
     * feasible. @return false if it could not move at all
     */
    bool GaitPlanner::shiftBody(float dx, float dy, float dt){
        GAIT_PROFILE_SCOPE(SHIFT_BODY);
        float distance = (float)GaitMath::sqrt(dx * dx + dy * dy);
        if(distance < EPSILON){
            return true;
        }
        float step = GaitMath::minf(distance, (hasRaisedLegs() ? config.quadShiftSpeed : BODY_SHIFT_SPEED) * dt);
        dx *= step / distance;
        dy *= step / distance;
        const SupportPolygon& support = stability.support();
        float lo = 0, hi = 1;
        candidate.set(pose.x + dx, pose.y + dy, pose.z, pose.yaw, pose.roll, pose.pitch);
        if(!isFeasible(candidate, support)){
            for(int k = 0; k < SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                candidate.set(pose.x + dx * mid, pose.y + dy * mid, pose.z, pose.yaw, pose.roll, pose.pitch);
                if(isFeasible(candidate, support)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
        }else{
            lo = 1;
        }
        pose.x += dx * lo;
        pose.y += dy * lo;
        // in the level body frame
        float c, s;
        pose.toWorldTrig(c, s);
        bodyShiftX += (dx * c + dy * s) * lo;
        bodyShiftY += (-dx * s + dy * c) * lo;
        return lo > 0;
    }

    /** Horizontal distance of leg i's foot from its neutral point (body frame), mm */
    float GaitPlanner::neutralOffset(int i){
        neutralPoint(i, point2);
        float dx = footBody[i][0] - point2[0];
        float dy = footBody[i][1] - point2[1];
        return (float)GaitMath::sqrt(dx * dx + dy * dy);
    }

    /**
     * How long until stance leg i runs out of room at the commanded velocity, s: out of reach, or too
     * close to a neighbour. Simulates the body moving ahead.
     * Any time beyond liftAheadTime means the same to liftLegs (not lifted now) - INFINITY is returned
     * as soon as that is certain, the rest of the look-ahead would only cost time.
     */
    float GaitPlanner::timeToLimit(int i){
        GAIT_PROFILE_SCOPE(TIME_TO_LIMIT);
        if(!isLegFeasibleAt(i, pose)){
            return 0;
        }
        float liftAhead = lifts.liftAheadFor(i);
        float horizon = GaitMath::maxf(URGENCY_HORIZON, liftAhead + URGENCY_STEP);
        float lo = 0, hi = -1;
        for(float t = URGENCY_STEP; t <= horizon + EPSILON; t += URGENCY_STEP){
            if(!isLegFeasibleAt(i, stepPose(t, 1))){
                hi = t;
                break;
            }
            lo = t;
            if(lo > liftAhead){
                return INFINITY;   // the result would be >= lo
            }
        }
        if(hi < 0){
            return INFINITY;
        }
        for(int k = 0; k < URGENCY_SEARCH_ITERATIONS; k++){
            float mid = (lo + hi) / 2;
            if(isLegFeasibleAt(i, stepPose(mid, 1))){
                lo = mid;
            }else{
                hi = mid;
            }
        }
        return lo;
    }

    /** Stance leg i within its comfort radius, reachable and clear of both neighbours with the body at `at` */
    bool GaitPlanner::isLegFeasibleAt(int i, const BodyPose& at){
        GAIT_PROFILE_SCOPE(LEG_FEASIBLE_AT);
        footAt(i, at, footI);
        neutralPoint(i, point2);
        float ox = footI[0] - point2[0], oy = footI[1] - point2[1];
        if(ox * ox + oy * oy > config.comfortRadius * config.comfortRadius){
            return false;
        }
        if(!poseTilt.level){
            // the feet in the body frame once; leg i's segment from the IK of the reach check (= the Java code)
            const Tilt& t = poseTilt;
            Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, footI[0], footI[1], footI[2], bodyI);
            Frames::bodyToLeg(legs[i], bodyI[0], bodyI[1], bodyI[2], point);
            if(!reach.inRealLeg(i, point[0], point[1], point[2]) || angles.tibia < config.minStanceKnee){
                return false;
            }
            clearance.segmentEndAt(legs[i], bodyI[0], bodyI[1], point, &angles, segmentEndI);
            for(int k = -1; k <= 1; k += 2){
                int j = neighbour(i, k);
                footAt(j, at, footNeighbour);
                Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, footNeighbour[0], footNeighbour[1], footNeighbour[2], footNeighbour);
                if(clearance.distanceFromEnd(legs[i], segmentEndI, legs[j], footNeighbour[0], footNeighbour[1], footNeighbour[2]) < config.legClearance){
                    return false;
                }
            }
            return true;
        }
        Frames::bodyToLeg(legs[i], footI[0], footI[1], footI[2], point);
        if(!reach.inLeg(i, point[0], point[1], point[2], poseTilt) || angles.tibia < config.minStanceKnee){
            return false;
        }
        // leg i's top view segment from the IK just done (= legDistance(i, footI, ...), one IK instead of three)
        clearance.segmentEndAt(legs[i], footI[0], footI[1], point, &angles, segmentEndI);
        for(int k = -1; k <= 1; k += 2){
            int j = neighbour(i, k);
            footAt(j, at, footNeighbour);
            if(clearance.distanceFromEnd(legs[i], segmentEndI, legs[j], footNeighbour[0], footNeighbour[1], footNeighbour[2]) < config.legClearance){
                return false;
            }
        }
        return true;
    }

    /** Foot position in the level body frame with the body at the given pose (swing feet move with the body) */
    void GaitPlanner::footAt(int i, const BodyPose& at, float* out){
        if(phase[i] == STANCE){
            Frames::worldToLevel(at, footWorld[i][0], footWorld[i][1], footWorld[i][2], out);
        }else{
            GaitMath::copy3(footBody[i], out);
        }
    }

    /** Velocity of a stance foot at (x, y) in the body frame: opposite to the body's own motion there (each component needs one coordinate) */
    float GaitPlanner::footVelocityX(float x, float y) const {
        return -(commandVx - commandYawRate * y);
    }

    float GaitPlanner::footVelocityY(float x, float y) const {
        return -(commandVy + commandYawRate * x);
    }

    /**
     * Distance along a horizontal ray (body frame) from an allowed point to the edge of leg i's reach
     * or to a collision with a neighbour. -1 if the start point itself is not allowed.
     */
    float GaitPlanner::reachAlongRay(int i, float x, float y, float z, float dx, float dy){
        return reachAlongRay(i, x, y, z, dx, dy, true);
    }

    /** @param neighbours also stop at a neighbour's foot (where it is now); false: the reach alone */
    float GaitPlanner::reachAlongRay(int i, float x, float y, float z, float dx, float dy, bool neighbours){
        GAIT_PROFILE_SCOPE(REACH_RAY);
        if(!isFootAllowedBy(i, x, y, z, neighbours)){
            return -1;
        }
        if(isFootAllowedBy(i, x + dx * RAY_LENGTH, y + dy * RAY_LENGTH, z, neighbours)){
            return RAY_LENGTH;
        }
        float lo = 0, hi = RAY_LENGTH;
        for(int k = 0; k < SEARCH_ITERATIONS; k++){
            float mid = (lo + hi) / 2;
            if(isFootAllowedBy(i, x + dx * mid, y + dy * mid, z, neighbours)){
                lo = mid;
            }else{
                hi = mid;
            }
        }
        return lo;
    }

    /** Neutral foot point of leg i on the ground (level body frame) - see NeutralPoints */
    void GaitPlanner::neutralPoint(int i, float* out){
        GAIT_PROFILE_SCOPE(NEUTRAL_POINT);
        neutral.point(i, out);
    }

    float GaitPlanner::maxStepHeight(){
        GAIT_PROFILE_SCOPE(MAX_STEP_HEIGHT);
        float result = MAX_STEP_SEARCH;
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                continue;
            }
            neutralPoint(i, point2);
            Frames::bodyToLeg(legs[i], point2[0], point2[1], point2[2], footI);
            if(reach.inLeg(i, footI[0], footI[1], footI[2] + result, poseTilt)){
                continue;
            }
            float lo = 0, hi = result;
            for(int k = 0; k < SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                if(reach.inLeg(i, footI[0], footI[1], footI[2] + mid, poseTilt)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            result = lo;
        }
        return result;
    }

    // ---------------------------------------------------------------- stability

    // ---------------------------------------------------------------- output

    void GaitPlanner::updateFeet(){
        GAIT_PROFILE_SCOPE(UPDATE_FEET);
        for(int i = 0; i < legCount; i++){
            if(phase[i] == RAISED){
                raised.foot(i, footBody[i], footLeg[i]);
            }else{
                if(phase[i] == STANCE){
                    const float* foot = footWorld[i];
                    Frames::worldToLevel(pose, foot[0], foot[1], foot[2], footBody[i]);
                }else{
                    swingLegs.position(i, footBody[i]);
                }
                Frames::bodyToLeg(legs[i], footBody[i][0], footBody[i][1], footBody[i][2], footLeg[i]);
                reach.levelLegToLeg(i, footLeg[i][0], footLeg[i][1], footLeg[i][2], footLeg[i], poseTilt);
            }
            if(kinematics.inverse(footLeg[i][0], footLeg[i][1], footLeg[i][2], angles)){
                jointNow[i][0] = angles.coxa;
                jointNow[i][1] = angles.femur;
                jointNow[i][2] = angles.tibia;
            }
        }
    }

    int GaitPlanner::getCrawlNext() const {
        return crawl.isActive() ? crawl.nextLeg() : -1;
    }

    void GaitPlanner::standUp(float bodyHeight){
        postures.standUp(bodyHeight);
    }

    void GaitPlanner::lieDown(){
        postures.lieDown();
    }

    void GaitPlanner::setQuadruped(bool on){
        postures.setQuadruped(on);
    }
}
