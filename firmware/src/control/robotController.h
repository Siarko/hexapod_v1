#ifndef CONTROL_ROBOT_CONTROLLER_H2S_H
#define CONTROL_ROBOT_CONTROLLER_H2S_H

#include <stdint.h>
#include "command.h"
#include "controllerWatchdog.h"
#include "gaitDriver.h"
#include "manualDriver.h"
#include "telemetry.h"
#include "../diagnostics/boardMode.h"
#include "../blackbox/record.h"

namespace Control {

    /**
     * What the robot does in walk / manual mode, one control tick at a time (cleanup F-INO - it was Hexapod.ino's
     * loop()): the gait from the start pose, the simulator's leg pose in manual, the steps back to the gait after
     * manual, the controller lost -> lie down -> the menu (ControllerWatchdog). It drives the two drivers and hands
     * back the servo commands, the mode change it wants and what to log - the caller owns the servos, the board UI,
     * the serial log and the black box. No Arduino dependencies, unit tested on the host (test_robot_controller).
     */
    class RobotController{
    public:
        static const int MAX_EVENTS = 8;

        /** Something to log: a serial line and / or a black box event (blackbox 0 = none) */
        struct Event{
            const char* text = nullptr;
            Blackbox::EventCode blackbox = (Blackbox::EventCode)0;
            uint32_t ms = 0;
            int32_t a = 0;
        };

        struct Input{
            BoardMode::Mode mode = BoardMode::MENU;
            /** The remote's command in effect (Control::effective) and whether it is fresh */
            Command command;
            bool fresh = false;
            /** Manual mode: the simulator's last pose, nullptr if none came yet */
            const Manual::Pose* pose = nullptr;
            uint32_t nowMs = 0;
            /** Board::LEG_AT names every leg - without it no leg is driven */
            bool legMapValid = true;
        };

        struct Output{
            /** The mode this tick ran in: MANUAL becomes WALK when the controller is lost (requested below) */
            BoardMode::Mode mode = BoardMode::MENU;
            /** A mode change for the board UI; == mode: none */
            BoardMode::Mode request = BoardMode::MENU;
            /** Manual: the simulator's pose was fresh */
            bool poseFresh = false;
            /** The controller got lost this tick: free its control token (a serial client never disconnects) */
            bool freeToken = false;
            /** Servo channel / angle pairs to send (walk / manual only) */
            int count = 0;
            int ids[GaitDriver::MAX_COMMANDS];
            float angles[GaitDriver::MAX_COMMANDS];
            int eventCount = 0;
            Event events[MAX_EVENTS];
        };

        /** @param tickS the control tick, s */
        RobotController(GaitDriver::Driver& gait, Manual::Driver& manual, float tickS)
            : gait(gait), manual(manual), tickS(tickS) {}

        /** The gait starts on this tick (walk / manual picked) - the caller opens the black box first */
        bool startsGait(BoardMode::Mode mode) const {
            return !running && isDriving(mode);
        }

        /** Walk or manual picked, its start delay too: the black box records every tick */
        static bool isPicked(BoardMode::Mode mode){
            return isDriving(mode) || mode == BoardMode::WALK_STARTING || mode == BoardMode::MANUAL_STARTING;
        }

        /** Walk or manual: the servos are driven (the telemetry goes out) */
        static bool isDriving(BoardMode::Mode mode){
            return mode == BoardMode::WALK || mode == BoardMode::MANUAL;
        }

        void tick(const Input& in, Output& out){
            out.mode = in.mode;
            out.request = in.mode;
            out.poseFresh = false;
            out.freeToken = false;
            out.count = 0;
            out.eventCount = 0;
            if(!isDriving(in.mode)){
                if(running){
                    running = false;
                    manual.stop();
                    log(out, "WALK -> stopped, servos hold their position\n");
                }
                return;
            }
            if(!running){
                // from wherever the legs are, with the calibration as it is now
                startGait(in, out);
                running = true;
                watchdog.begin();
            }
            if(watchdog.isLost() && out.mode == BoardMode::MANUAL){
                // the legs step back to the gait's pose first (WALK after MANUAL), then the gait lies down
                out.mode = BoardMode::WALK;
                out.request = BoardMode::WALK;
            }
            // lost: the gait gets the lie down command (the state / black box keep what came from the remote)
            Command command = watchdog.isLost() ? ControllerWatchdog::lieDownCommand(in.nowMs) : in.command;
            bool fresh = in.fresh || watchdog.isLost();
            if(out.mode == BoardMode::MANUAL){
                out.poseFresh = manualTick(in, out);
            }else if(manual.isActive()){
                returnFromManualTick(command, fresh, in.nowMs, out);
            }else{
                gaitTick(command, fresh, in.nowMs, out);
            }
            watchController(out.mode == BoardMode::MANUAL ? out.poseFresh : in.fresh, in.nowMs, out);
        }

        /** What the servos were told this tick: the manual driver's while it holds / steps back, else the gait's */
        void fillTelemetry(TelemetrySample& sample, uint32_t nowMs) const {
            if(manual.isActive()){
                manual.fillTelemetry(sample, nowMs, gait.getPlanner().getPose());
            }else{
                gait.fillTelemetry(sample, nowMs);
            }
        }

        /** Legs the servos can't drive, of the driver in charge */
        int getInvalidLegs() const {
            return manual.isActive() ? manual.getInvalidLegs() : gait.getInvalidLegs();
        }

        /** Manual: holding the simulator's pose (not posing the legs, not stepping back to the gait) */
        bool isManualHolding() const {
            return manual.isActive() && !manual.isReturning() && !manual.isReturned();
        }

        /** The manual driver has the legs: holding or stepping back to the gait */
        bool isManualActive() const { return manual.isActive(); }
        bool isManualReturning() const { return manual.isReturning(); }
        bool isControllerLost() const { return watchdog.isLost(); }

    private:
        GaitDriver::Driver& gait;
        Manual::Driver& manual;
        const float tickS;
        ControllerWatchdog watchdog;
        /** Walk / manual mode: the gait was started */
        bool running = false;

        static void log(Output& out, const char* text, Blackbox::EventCode code = (Blackbox::EventCode)0,
                        uint32_t ms = 0, int32_t a = 0){
            if(out.eventCount < MAX_EVENTS){
                Event& e = out.events[out.eventCount++];
                e.text = text;
                e.blackbox = code;
                e.ms = ms;
                e.a = a;
            }
        }

        /** Gait from the start pose; it uses the current calibration (boardConfig.h defaults or saved in NVS) */
        void startGait(const Input& in, Output& out){
            if(!in.legMapValid){
                log(out, "GAIT -> leg positions (Board::LEG_AT in boardConfig.h) not set - legs are not driven\n");
                return;
            }
            bool started = gait.begin();
            log(out, started ? "GAIT -> rest pose (remote ON stands up)\n" : "GAIT -> rest pose not reachable - legs are not driven\n",
                Blackbox::EV_GAIT_START, in.nowMs, started);
        }

        /**
         * Normal operation: the gait planner walks as the remote commands (GaitDriver). A stale command
         * counts as centred joysticks (Control::effective) - the robot stops.
         */
        void gaitTick(const Command& command, bool fresh, uint32_t nowMs, Output& out){
            out.count = gait.tick(command, fresh, tickS, nowMs, out.ids, out.angles);
        }

        /** Servo commands of the manual driver (the simulator's pose, or the steps back to the gait) */
        void manualDriverTick(const Manual::Pose* pose, bool fresh, Output& out){
            out.count = manual.tick(pose, fresh, tickS, out.ids, out.angles);
        }

        /** The gait's last joint angles (its planner is frozen in manual mode) */
        void gaitJoints(Gait::JointAngles* out) const {
            for(int i = 0; i < GaitDriver::LEG_COUNT; i++){
                out[i] = gait.getJoints(i);
            }
        }

        /**
         * MANUAL: the legs as the simulator sets them, starting from where they are. Coming from the menu the gait
         * first poses the legs (the rest pose, all at once - one tick) as for walking.
         * @return the remote's pose is fresh
         */
        bool manualTick(const Input& in, Output& out){
            if(!manual.isActive()){
                if(!gait.isRunning()){
                    gaitTick(Command(), false, in.nowMs, out);   // posing the legs - nothing else happens
                    return false;
                }
                Gait::JointAngles start[GaitDriver::LEG_COUNT];
                gaitJoints(start);
                manual.begin(start);
                log(out, "MANUAL -> holding the pose, the simulator sets the legs\n");
            }else if(manual.isReturning() || manual.isReturned()){
                // back to manual while stepping back to the gait: hold where the legs are now
                Gait::JointAngles here[GaitDriver::LEG_COUNT];
                for(int i = 0; i < GaitDriver::LEG_COUNT; i++){
                    here[i] = manual.getJoints(i);
                }
                manual.begin(here);
            }
            bool fresh = in.pose != nullptr && ageMs(in.pose->receivedMs, in.nowMs) < (int32_t)Manual::TIMEOUT_MS;
            manualDriverTick(in.pose, fresh, out);
            return fresh;
        }

        /** WALK after MANUAL: the legs step back to where the frozen gait had them, then the gait goes on */
        void returnFromManualTick(const Command& command, bool fresh, uint32_t nowMs, Output& out){
            if(!manual.isReturning() && !manual.isReturned()){
                Gait::JointAngles to[GaitDriver::LEG_COUNT];
                gaitJoints(to);
                manual.startReturn(to);
                log(out, "WALK -> legs step back to the gait's pose\n", Blackbox::EV_MANUAL_RETURN, nowMs);
            }
            if(manual.isReturned()){
                manual.stop();
                log(out, "WALK -> the gait goes on\n");
                gaitTick(command, fresh, nowMs, out);
                return;
            }
            manualDriverTick(nullptr, false, out);
        }

        /**
         * After the tick: nothing from the controller for CONTROLLER_LOST_MS -> it lies down (the gait gets the lie
         * down command), then the menu (cleanup B26)
         */
        void watchController(bool heard, uint32_t nowMs, Output& out){
            if(watchdog.update(heard, nowMs)){
                out.freeToken = true;
                log(out, "WALK -> the controller is lost: lying down, then the menu\n", Blackbox::EV_CONTROLLER_LOST, nowMs, 1);
            }
            if(!watchdog.isLost()){
                return;
            }
            bool rested = gait.isStarted() && !manual.isActive()
                && gait.getPlanner().getPosture() == Gait::GaitPlanner::RESTING;
            bool givenUp = !gait.isStarted() || watchdog.lyingDownTimedOut(nowMs);
            // the board UI takes MENU from walk / manual always
            if(rested || givenUp){
                out.request = BoardMode::MENU;
                log(out, rested ? "WALK -> lying, the menu (controller lost)\n" : "WALK -> lying down timed out, the menu (controller lost)\n",
                    Blackbox::EV_CONTROLLER_LOST, nowMs, rested ? 2 : 3);
            }
        }
    };
}

#endif
