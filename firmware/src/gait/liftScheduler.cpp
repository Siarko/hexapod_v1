#include "liftScheduler.h"
#include "gaitProfile.h"
#include "gaitPlanner.h"

namespace Gait {

    void LiftScheduler::liftLegs(float dt){
        GAIT_PROFILE_SCOPE(LIFT_LEGS);
        int blockedByStability = -1;
        int stanceCount = 0;
        for(int i = 0; i < legCount; i++){
            SwingLegs::Swing& swing = planner.swings[i];
            if(swing.rest > 0){
                swing.rest = GaitMath::maxf(0, swing.rest - dt);
            }
            // a foot just put down (SwingLegs::putDown) rests: its neighbour goes first
            considered[i] = planner.phase[i] != GaitPlanner::STANCE || swing.rest > 0;
            waiting[i] = false;
            if(planner.phase[i] == GaitPlanner::STANCE){
                stanceCount++;
                urgency[i] = planner.urgency(i);
            }
        }
        // Most urgent first; at most one pass over the legs
        while(stanceCount > GaitPlanner::MIN_STANCE_LEGS){
            int best = -1;
            for(int i = 0; i < legCount; i++){
                if(!considered[i] && (best < 0 || urgency[i] < urgency[best])){
                    best = i;
                }
            }
            if(best < 0){
                break;
            }
            considered[best] = true;
            if(urgency[best] > liftAheadFor(best)){
                continue;   // a less urgent leg with slower steps may still be due
            }
            if(hasSwingingNeighbour(best)){
                waiting[best] = true;
                continue;
            }
            // a less urgent leg must not take the turn of a waiting neighbour (fast walking: a leg is due
            // again as soon as it lands - lifting it again would keep the neighbour waiting forever)
            if(hasWaitingNeighbour(best)){
                continue;
            }
            if(!planner.stability.isStableWithout(best)){
                if(blockedByStability < 0){
                    blockedByStability = best;
                }
                continue;
            }
            if(lift(best)){
                stanceCount--;
            }
        }
        if(blockedByStability >= 0 && planner.phase[blockedByStability] == GaitPlanner::STANCE){
            planner.shiftBodyTowardsSupportWithout(blockedByStability, dt);
        }
    }

    bool LiftScheduler::lift(int i){
        planner.swingLegs.rememberLiftOffset(i);
        // the body waits (blocked): the neighbours won't move as the command says - don't predict them
        if(!planner.swingLegs.chooseFoothold(i, planner.swings[i].target, planner.speedScale > GaitPlanner::BLOCKED_SCALE)){
            return false;
        }
        planner.swingLegs.start(i, config.swingDuration, config.stepHeight);
        planner.swings[i].lastWalkTime = planner.swings[i].time;
        return true;
    }

    float LiftScheduler::liftAheadFor(int i) const {
        return config.liftAheadTime * GaitMath::maxf(1, planner.swings[i].lastWalkTime / config.swingDuration);
    }

    bool LiftScheduler::hasSwingingNeighbour(int i) const {
        return planner.phase[planner.nextLeg(i)] == GaitPlanner::SWING || planner.phase[planner.previousLeg(i)] == GaitPlanner::SWING;
    }

    bool LiftScheduler::hasWaitingNeighbour(int i) const {
        return waiting[planner.nextLeg(i)] || waiting[planner.previousLeg(i)];
    }
}
