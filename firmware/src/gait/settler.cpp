#include "settler.h"
#include "gaitProfile.h"
#include "gaitPlanner.h"
#include <float.h>

namespace Gait {

    /** Settling (and posture) steps are this much lower than walking steps, but at least settleStepHeight, mm */
    static const float STEP_LOWER = 5;
    /** The offset of the leg that blocks levelling (tiltBlockingLeg): it goes first */
    static const float FIRST = FLT_MAX;

    /**
     * Standing still: feet away from their neutral points step back there, the furthest first, under
     * the same rules as walking (no neighbour in the air, the rest keeps the centre of mass inside the
     * support polygon, foothold clear of the neighbours). The body does not move.
     */
    void Settler::settle(){
        GAIT_PROFILE_SCOPE(SETTLE);
        if(planner.hasRaisedLegs() || planner.postures.posture == GaitPlanner::RAISING_LEGS){
            settleShifting();
            return;
        }
        int stanceCount = 0;
        for(int i = 0; i < legCount; i++){
            considered[i] = planner.phase[i] != GaitPlanner::STANCE;
            if(planner.phase[i] == GaitPlanner::STANCE){
                stanceCount++;
            }
        }
        while(stanceCount > GaitPlanner::MIN_STANCE_LEGS){
            int best = -1;
            float bestOffset = planner.heightSpeed != 0 ? config.movingSettleTolerance : config.settleTolerance;
            for(int i = 0; i < legCount; i++){
                if(!considered[i]){
                    float offset = i == planner.tiltBlockingLeg ? FIRST : planner.neutralOffset(i);
                    if(offset > bestOffset){
                        best = i;
                        bestOffset = offset;
                    }
                }
            }
            if(best < 0){
                break;
            }
            considered[best] = true;
            if(planner.phase[planner.nextLeg(best)] == GaitPlanner::SWING || planner.phase[planner.previousLeg(best)] == GaitPlanner::SWING || !planner.stability.isStableWithout(best)){
                continue;
            }
            planner.neutralPoint(best, nextSwing);
            if(!planner.swingLegs.isFootholdClear(best, nextSwing)){
                continue;
            }
            GaitMath::copy3(nextSwing, planner.swings[best].target);
            planner.swingLegs.start(best, duration(), stepHeight());
            stanceCount--;
        }
    }

    /**
     * settle on four legs (and on six into the quadruped stance): lifting a leg may need the body shifted
     * towards the others first. The feet are judged against their neutral points moved by those shifts
     * (bodyShift: the body is that far from where it was, so the feet belong that much the other way) - one leg
     * at a time, the body shifting before it when needed. When every foot is in place, the body moves back -
     * then each foot is at its neutral point.
     */
    void Settler::settleShifting(){
        int count = 0;
        for(int i = 0; i < legCount; i++){
            if(planner.phase[i] == GaitPlanner::RAISED){
                continue;
            }
            if(planner.phase[i] != GaitPlanner::STANCE){
                return;     // one leg in the air at a time
            }
            count++;
        }
        if(count < Crawl::LEGS){
            return;
        }
        int best = -1;
        float bestOffset = planner.heightSpeed != 0 ? config.movingSettleTolerance : config.settleTolerance;
        for(int i = 0; i < legCount; i++){
            if(planner.phase[i] != GaitPlanner::STANCE){
                continue;
            }
            planner.neutralPoint(i, point2);
            float offset = i == planner.tiltBlockingLeg ? FIRST
                    : (float)GaitMath::hypot(planner.footBody[i][0] - point2[0] + planner.bodyShiftX, planner.footBody[i][1] - point2[1] + planner.bodyShiftY);
            if(offset > bestOffset){
                best = i;
                bestOffset = offset;
            }
        }
        if(best < 0){
            // the feet in place: the body back (world frame)
            float c, s;
            planner.pose.toWorldTrig(c, s);
            planner.shiftBody(-planner.bodyShiftX * c + planner.bodyShiftY * s, -planner.bodyShiftX * s - planner.bodyShiftY * c, planner.lastDt);
            return;
        }
        if(!planner.stability.isStableWithout(best)){
            planner.shiftBodyTowardsSupportWithout(best, planner.lastDt);
            return;
        }
        planner.neutralPoint(best, nextSwing);
        nextSwing[0] -= planner.bodyShiftX;
        nextSwing[1] -= planner.bodyShiftY;
        if(!planner.swingLegs.isFootholdClear(best, nextSwing)){
            return;
        }
        GaitMath::copy3(nextSwing, planner.swings[best].target);
        planner.swingLegs.start(best, duration(), stepHeight());
    }

    float Settler::duration() const {
        return planner.postures.posture == GaitPlanner::STANDING ? config.settleSwingDuration : config.postureSwingDuration;
    }

    float Settler::stepHeight() const {
        return GaitMath::maxf(config.settleStepHeight, config.stepHeight - STEP_LOWER);
    }
}
