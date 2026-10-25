#ifndef GAIT_PROFILE_H2S_H
#define GAIT_PROFILE_H2S_H

/*
 * Where the planner's time goes (B29) - only with -D GAIT_PROFILE (env gait-profile; native: the test build flag),
 * otherwise GAIT_PROFILE_SCOPE is nothing. Each scope adds its time to its section: inclusive (with the sections it
 * calls) and self (without them), the calls; per tick, and summed over all ticks and over the slow ticks (the
 * planner's tick over SLOW_US). Clock: the CPU's cycle counter on the ESP32, steady_clock on the host.
 * Not portable core code (Java has no counterpart) - a measuring tool, single threaded (the control loop).
 */
#ifdef GAIT_PROFILE

#include <stdint.h>
#ifndef ARDUINO
#include <chrono>
#endif

namespace Gait {
namespace Profile {

    enum Section {
        TICK, TILT, GOVERNOR, HEIGHT, MOVE_BODY, CRAWL, SWING_ADVANCE, RAISED, LIFT_LEGS, SETTLE, POSTURES,
        UPDATE_FEET, STABILITY,
        // inside the above
        FEASIBILITY, LEG_FEASIBLE_AT, TIME_TO_LIMIT, REACH_RAY, CLEAR_OF, SHIFT_BODY, SWING_REPLAN, SWING_POSITION,
        WOULD_GET_CLOSER, CHOOSE_FOOTHOLD, FOOTHOLD_CLEAR, NEUTRAL_POINTS, MAX_STEP_HEIGHT, GOVERNOR_LEG, FOOT_ALLOWED, REACH, LEG_DISTANCE, SEGMENT_END, PAIR_CLEARANCE, SUPPORT_MARGIN, NEUTRAL_POINT,
        IK, FK,
        COUNT
    };

    inline const char* name(int s){
        static const char* const NAMES[COUNT] = {
            "tick", "tilt", "governor", "height", "moveBody", "crawl", "swingAdvance", "raised", "liftLegs", "settle",
            "postures", "updateFeet", "stability",
            "feasibility", "legFeasibleAt", "timeToLimit", "reachAlongRay", "isClearOf", "shiftBody", "swingReplan",
            "swingPosition", "wouldGetCloser", "chooseFoothold", "footholdClear", "neutralPoints", "maxStepHeight",
            "governorLeg", "footAllowed", "reach", "legDistance", "segmentEnd", "pairClearance",
            "supportMargin", "neutralPoint", "IK", "FK",
        };
        return NAMES[s];
    }

    /** A tick whose planner part took longer than this is slow, us */
    const uint32_t SLOW_US = 10000;

    struct Totals {
        uint64_t inclusive[COUNT];
        uint64_t self[COUNT];
        uint32_t calls[COUNT];
        uint32_t ticks;
        void clear(){ *this = Totals(); }
        void add(const Totals& t){
            for(int s = 0; s < COUNT; s++){
                inclusive[s] += t.inclusive[s];
                self[s] += t.self[s];
                calls[s] += t.calls[s];
            }
            ticks += t.ticks;
        }
    };

    struct State {
        Totals tick;       // the tick in progress
        Totals all;        // every tick since clear()
        Totals slow;       // the slow ones
        Totals worst;      // the slowest tick
        uint32_t cyclesPerUs;
        struct Frame { uint32_t start; uint32_t child; int section; };
        Frame stack[24];
        int depth;
    };

    inline State& state(){
        static State s = {};
        return s;
    }

    inline uint32_t now(){
#ifdef ARDUINO
        uint32_t cycles;   // the Xtensa cycle counter (core-macros.h would #define quad - a planner field)
        asm volatile("rsr %0, ccount" : "=r"(cycles));
        return cycles;
#else
        return (uint32_t)std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
#endif
    }

    /** Clock units per microsecond: the CPU clock on the ESP32, 1000 (ns) on the host */
    inline uint32_t unitsPerUs(){
#ifdef ARDUINO
        return 240;
#else
        return 1000;
#endif
    }

    inline void enter(int section){
        State& s = state();
        if(s.depth < 24){
            s.stack[s.depth] = {now(), 0, section};
        }
        s.depth++;
    }

    inline void exit(int section){
        State& s = state();
        s.depth--;
        if(s.depth >= 24){
            return;
        }
        State::Frame f = s.stack[s.depth];
        uint32_t duration = now() - f.start;
        s.tick.inclusive[section] += duration;
        s.tick.self[section] += duration - f.child;
        s.tick.calls[section]++;
        if(s.depth > 0 && s.depth <= 24){
            s.stack[s.depth - 1].child += duration;
        }
        if(section == TICK && s.depth == 0){
            s.tick.ticks = 1;
            s.all.add(s.tick);
            if(s.tick.inclusive[TICK] > SLOW_US * unitsPerUs()){
                s.slow.add(s.tick);
            }
            if(s.tick.inclusive[TICK] > s.worst.inclusive[TICK]){
                s.worst = s.tick;
            }
            s.tick.clear();
        }
    }

    inline void clear(){
        State& s = state();
        s.all.clear();
        s.slow.clear();
        s.worst.clear();
        s.tick.clear();
    }

    /**
     * The sums so far as text lines to out(line, context): per section calls / inclusive / self per tick (us) over all
     * ticks, the slow ones, and the worst tick; sections with no calls left out (gaitProfile.cpp - stdio.h there:
     * it would #define quad, a planner field)
     */
    void report(void (*out)(const char* line, void* context), void* context);

    struct Scope {
        int section;
        explicit Scope(int section) : section(section){ enter(section); }
        ~Scope(){ exit(section); }
    };
}
}

#define GAIT_PROFILE_CAT2(a, b) a##b
#define GAIT_PROFILE_CAT(a, b) GAIT_PROFILE_CAT2(a, b)
#define GAIT_PROFILE_SCOPE(section) ::Gait::Profile::Scope GAIT_PROFILE_CAT(gaitProfile_, __LINE__)(::Gait::Profile::section)

#else
#define GAIT_PROFILE_SCOPE(section)
#endif

#endif
