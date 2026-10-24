#include "walkScreens.h"
#include <WiFi.h>
#include "../blackbox/blackbox.h"
#include "../hardware/battery.h"
#include "../hardware/legConfig.h"

namespace WalkScreens {

    void drawWalk(U8G2& display, const Control::Command& command, bool fresh, const GaitDriver::Driver& gaitDriver,
                  const Control::RobotController& robotController, const ControlLoop& controlLoop){
        char line[32];
        display.clearBuffer();
        display.setFont(u8g2_font_6x10_tf);
        display.drawStr(0, 9, Blackbox::status().state == Blackbox::RECORDING ? "WALK REC" : "WALK");
        // battery now and its lowest value in the last second - sags under load show there
        BatterySense::describe(line, sizeof(line));
        int n = strlen(line);
        if(BatterySense::monitor().isValid()){
            snprintf(line + n, sizeof(line) - n, " m%.2f", BatterySense::monitor().getMinVolts());
        }
        display.drawStr(display.getDisplayWidth() - display.getStrWidth(line), 9, line);

        if(WiFi.getMode() & WIFI_MODE_AP){
            snprintf(line, sizeof(line), "AP %s", WiFi.softAPIP().toString().c_str());
        }else if(WiFi.status() == WL_CONNECTED){
            snprintf(line, sizeof(line), "WiFi %s", WiFi.localIP().toString().c_str());
        }else{
            snprintf(line, sizeof(line), "WiFi connecting...");
        }
        display.drawStr(0, 20, line);

        if(robotController.isControllerLost()){
            snprintf(line, sizeof(line), "controller lost: down");
        }else if(fresh){
            snprintf(line, sizeof(line), "L %4d %4d R %4d %4d", command.leftX, command.leftY, command.rightX, command.rightY);
        }else{
            snprintf(line, sizeof(line), "no control - neutral");
        }
        display.drawStr(0, 31, line);

        const Gait::GaitPlanner& planner = gaitDriver.getPlanner();
        if(!gaitDriver.isStarted()){
            snprintf(line, sizeof(line), LegConfig::isLegMapValid() ? "GAIT: no start pose" : "GAIT: no LEG_AT map");
        }else{
            // legs in the planner's order around the body, '^' = stepping, '"' = raised (four legs mode)
            char legs[GaitDriver::LEG_COUNT + 1];
            for(int i = 0; i < GaitDriver::LEG_COUNT; i++){
                legs[i] = planner.getPhase(i) == Gait::GaitPlanner::SWING ? '^'
                        : planner.getPhase(i) == Gait::GaitPlanner::RAISED ? '"' : '_';
            }
            legs[GaitDriver::LEG_COUNT] = 0;
            static const char* POSTURES[] = {"REST", "UP..", "WALK", "DOWN", "4UP.", "4DN."};
            static_assert(sizeof(POSTURES) / sizeof(POSTURES[0]) == Gait::GaitPlanner::LOWERING_LEGS + 1, "a name per posture");
            snprintf(line, sizeof(line), "%s h%2.0f %s %3.0f%%%s", POSTURES[planner.getPosture()], planner.getPose().z, legs,
                     planner.getSpeedScale() * 100, gaitDriver.getInvalidLegs() ? "!" : "");
        }
        display.drawStr(0, 42, line);

        snprintf(line, sizeof(line), "loop %4.1fms over %u", controlLoop.getMaxWorkUs() / 1000.0f,
                 (unsigned)controlLoop.getOverruns());
        display.drawStr(0, 53, line);
        display.drawStr(0, 63, "hold P: menu");
    }

    void drawManual(U8G2& display, bool fresh, const Control::RobotController& robotController,
                    const ControlLoop& controlLoop){
        char line[32];
        display.clearBuffer();
        display.setFont(u8g2_font_6x10_tf);
        bool rec = Blackbox::status().state == Blackbox::RECORDING;
        display.drawStr(0, 9, robotController.isManualReturning() ? (rec ? "WALK<- REC" : "WALK<-") : (rec ? "MANUAL REC" : "MANUAL"));
        BatterySense::describe(line, sizeof(line));
        display.drawStr(display.getDisplayWidth() - display.getStrWidth(line), 9, line);
        display.drawStr(0, 20, !robotController.isManualActive() ? "posing the legs..." : fresh ? "pose from the simulator" : "holding (no simulator)");
        snprintf(line, sizeof(line), "loop %4.1fms over %u", controlLoop.getMaxWorkUs() / 1000.0f,
                 (unsigned)controlLoop.getOverruns());
        display.drawStr(0, 53, line);
        display.drawStr(0, 63, "hold P: menu");
    }
}
