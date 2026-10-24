#include "crawl.h"
#include "gaitPlanner.h"

namespace Gait {

    /** Below this body speed (mm/s) the crawl order is the one for turning in place */
    static const float MIN_SPEED = 2;
    /** sin 45 deg: |sin 2 x direction| above it = within 22.5 deg of a diagonal */
    static const float DIAGONAL_SIN = 0.7071f;

    int Crawl::nextLeg() const {
        return swayLeg >= 0 && planner.phase[swayLeg] != GaitPlanner::RAISED ? swayLeg : -1;
    }

    /**
     * liftLegs on four legs: the crawl - one leg in the air at a time, in a fixed order (crawlNext): a hind leg,
     * the fore leg on its side, the other hind leg, the other fore leg (hind / fore along the motion). Every lift
     * needs the body shifted first (the other three's triangle has the middle on its edge); the order makes each
     * shift short. Choosing the leg freely (urgency, slack, cost) kept swinging the body between legs or stepping
     * one leg on the spot. The body shifts for the next leg at once; once the leg is due (or the body is blocked)
     * the body waits for the shift, and the leg steps when stable.
     */
    void Crawl::liftLegs(float dt){
        // the body could not follow the command (not waiting for a shift: speedScale is 0 then)
        bool blocked = !swayHold && planner.speedScale <= GaitPlanner::BLOCKED_SCALE;
        swayHold = false;
        int next = nextInOrder();
        swayLeg = next;
        for(int i = 0; i < legCount; i++){
            if(planner.phase[i] == GaitPlanner::SWING){
                // While a leg is in the air the body does not run past the edge of the next leg's triangle (its
                // landing point counts): it would have to come back before that leg (a small step back after every
                // second step - the middle legs, ~13 mm). It stops instead.
                if(next >= 0 && planner.stability.swayNeed(next, sway) > -Stability::SWAY_EXTRA && isAgainstMotion(sway[0], sway[1])){
                    swayHold = true;
                }
                return;
            }
        }
        if(next < 0){
            return;
        }
        bool due = blocked;
        for(int i = 0; i < legCount; i++){
            if(planner.phase[i] == GaitPlanner::STANCE){
                float urgency = i == planner.tiltBlockingLeg ? 0 : planner.timeToLimit(i);
                due |= i == next ? urgency <= planner.lifts.liftAheadFor(i) : urgency <= 0;
            }
        }
        if(!planner.stability.isStableWithout(next)){
            if(!swayFor(next, dt) && due){
                // the shift is not possible (a leg out of its reach that way): the next leg in the order goes first
                crawlLast = next;
            }
            // a due leg: the body waits for the shift (walking it often runs away from the triangle faster)
            swayHold = due;
        }else if(due && planner.lifts.lift(next)){
            crawlLast = next;
        }
    }

    /**
     * The next leg of the crawl: the order hind A, fore A, hind B, fore B goes on from the last leg that stepped
     * (crawlLast). Hind / fore: the two feet behind / ahead along the body's motion (their neutral points), A / B:
     * the two sides of it. Turning in place: around the body against the turn. -1: no motion or not four legs.
     */
    int Crawl::nextInOrder(){
        int count = 0;
        for(int i = 0; i < legCount; i++){
            if(planner.phase[i] != GaitPlanner::RAISED){
                if(count == 4){
                    return -1;
                }
                fourLegs[count++] = i;
            }
        }
        if(count != 4){
            return -1;
        }
        float mx = planner.commandVx, my = planner.commandVy;
        float speed = (float)GaitMath::sqrt(mx * mx + my * my);
        if(speed < MIN_SPEED){
            if(planner.commandYawRate == 0){
                return -1;
            }
            // turning in place: around the body (the legs' order around it), against the turn
            int last = indexIn(fourLegs, crawlLast);
            if(last < 0){
                return fourLegs[0];
            }
            return fourLegs[(last + (planner.commandYawRate > 0 ? 3 : 1)) % 4];
        }
        mx /= speed;
        my /= speed;
        // sort by the neutral point along the motion: [0], [1] hind, [2], [3] fore
        for(int k = 0; k < 4; k++){
            planner.neutralPoint(fourLegs[k], point);
            keys[k] = point[0] * mx + point[1] * my;
            sides[k] = mx * point[1] - my * point[0];
        }
        for(int a = 1; a < 4; a++){
            for(int b = a; b > 0 && keys[b] < keys[b - 1]; b--){
                swap(b, b - 1);
            }
        }
        // the sequence: hind A, the fore leg on its side, hind B, the other fore leg
        bool sameSide = sides[0] * sides[2] > 0;
        order[0] = fourLegs[0];
        // walking diagonally (within 22.5 deg of 45 deg): the diagonal order - hind A, the fore leg on the other side
        bool diagonal = fabsf(2 * mx * my) > DIAGONAL_SIN;
        bool firstFore2 = sameSide != diagonal;
        order[1] = firstFore2 ? fourLegs[2] : fourLegs[3];
        order[2] = fourLegs[1];
        order[3] = firstFore2 ? fourLegs[3] : fourLegs[2];
        int last = indexIn(order, crawlLast);
        if(last < 0){
            // start with the hind leg further behind its neutral point
            return behindNeutral(order[0]) >= behindNeutral(order[2]) ? order[0] : order[2];
        }
        return order[(last + 1) % 4];
    }

    void Crawl::swap(int a, int b){
        int leg = fourLegs[a];
        fourLegs[a] = fourLegs[b];
        fourLegs[b] = leg;
        float key = keys[a];
        keys[a] = keys[b];
        keys[b] = key;
        float side = sides[a];
        sides[a] = sides[b];
        sides[b] = side;
    }

    /** Index of `leg` in a crawl array of 4, -1 if not there */
    int Crawl::indexIn(const int* order, int leg){
        for(int k = 0; k < 4; k++){
            if(order[k] == leg){
                return k;
            }
        }
        return -1;
    }

    /** Whether the direction (world frame) is against the commanded motion of the body */
    bool Crawl::isAgainstMotion(float dx, float dy) const {
        float c, s;
        planner.pose.toWorldTrig(c, s);
        return dx * (planner.commandVx * c - planner.commandVy * s) + dy * (planner.commandVx * s + planner.commandVy * c) < 0;
    }

    /** How far behind its neutral point the foot of stance leg i is along the foot's motion, mm */
    float Crawl::behindNeutral(int i){
        planner.neutralPoint(i, point);
        float ux = planner.footVelocityX(point[0], point[1]);
        float uy = planner.footVelocityY(point[0], point[1]);
        float speed = (float)GaitMath::sqrt(ux * ux + uy * uy);
        return speed < GaitPlanner::EPSILON ? 0 : ((planner.footBody[i][0] - point[0]) * ux + (planner.footBody[i][1] - point[1]) * uy) / speed;
    }

    /**
     * On four legs: shift the body as little as it takes to lift leg `lifted` (swayNeed) - towards the middle of
     * the triangle it was ~45 mm, and every shift costs the legs reach (walking stalled)
     */
    bool Crawl::swayFor(int lifted, float dt){
        float need = planner.stability.swayNeed(lifted, sway);
        if(need > 0 && need < INFINITY){
            return planner.shiftBody(sway[0] * need, sway[1] * need, dt);
        }
        return true;
    }
}
