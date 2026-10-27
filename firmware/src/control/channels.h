#ifndef CONTROL_CHANNELS_H2S_H
#define CONTROL_CHANNELS_H2S_H

#include "commandMailbox.h"
#include "fifo.h"
#include "mailbox.h"
#include "manualPose.h"
#include "robotState.h"
#include "telemetry.h"
#include "../diagnostics/boardMode.h"
#include "../blackbox/record.h"

namespace Control {

    /** Events waiting for the web task (a burst: standing up, a session's start) */
    const int EVENT_QUEUE = 16;
    /** Remote button presses waiting for the control loop (one a tick) */
    const int BUTTON_QUEUE = 8;

    /** WebSocket -> control loop: walk / manual / menu (setMode); seq tells a new request from the one already done */
    struct ModeRequest{
        BoardMode::Mode target;   // WALK, MANUAL or MENU
        uint32_t seq;
    };

    /** What the control loop (core 1) and the web side (the web task, AsyncTCP - core 0) hand each other */
    struct Channels{
        /** The remote's latest command (controlUpdate) */
        CommandMailbox commands;
        Mailbox<ModeRequest> modes;
        /** imuLevel requests: a new number = a new request */
        Mailbox<uint32_t> imuLevelRequests;
        /** The remote's joystick buttons (button command, Buttons::Button) for the OLED's screens */
        Fifo<uint8_t> buttons;
        /** The simulator's leg pose (manualPose) */
        Mailbox<Manual::Pose> manualPoses;
        /** What the robot is doing, sent to the remotes (robotState) */
        Mailbox<RobotState> states;
        /** What each tick commanded, only while a client asked for it (telemetry) */
        Fifo<TelemetrySample> telemetry;
        /** Set by the web task: some client wants the telemetry */
        volatile bool telemetryWanted = false;
        /** The health monitor's self-repair for the web task (Health::Repair; it sets it back to none) - the menu only */
        volatile uint8_t repair = 0;
        /** The IMU while the servos are not driven (only while a client wants the telemetry) */
        Fifo<ImuSample> imuSamples;
        /** The black box's events, recorded or not (Blackbox::setEventListener), to the remotes ("event") */
        Fifo<Blackbox::Event> events;
        /** Samples the control loop could not queue (the web task was too slow), since boot */
        volatile uint32_t telemetryDropped = 0;

        /** Before the web task starts */
        void begin(){
            commands.begin();
            states.begin();
            manualPoses.begin();
            modes.begin();
            imuLevelRequests.begin();
            telemetry.begin(TELEMETRY_QUEUE);
            imuSamples.begin(IMU_QUEUE);
            events.begin(EVENT_QUEUE);
            buttons.begin(BUTTON_QUEUE);
        }
    };
}

#endif
