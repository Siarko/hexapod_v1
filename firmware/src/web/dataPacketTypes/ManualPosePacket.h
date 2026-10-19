#ifndef MANUAL_POSE_PACKET_H2S_H
#define MANUAL_POSE_PACKET_H2S_H

#include "../AbstractDataPacket.h"
#include "../../control/manualDriver.h"

/**
 * Remote -> robot in manual mode: {"type":"manualPose","data":{"joints":[j0..j17]}} - geometric joint
 * angles of the planner legs (LF, LM, LB, RB, RM, RF; coxa, femur, tibia) in 0.1 deg, like the telemetry.
 * Only from the controlling client (token). Include in one translation unit only (Hexapod.ino).
 */
class ManualPosePacket : public AbstractDataPacket{
    private:
    float joints[Manual::LEG_COUNT * 3] = {};
    bool complete = false;

    public:
    static const String ID;

    void deserialize(JsonVariant variant){
        JsonArray list = variant["joints"].as<JsonArray>();
        complete = !list.isNull() && list.size() == Manual::LEG_COUNT * 3;
        if(!complete){
            return;
        }
        for(int j = 0; j < Manual::LEG_COUNT * 3; j++){
            joints[j] = (list[j] | 0) * (float)(M_PI / 1800);
        }
    }

    void serialize(JsonObject object){
        JsonArray list = object.createNestedArray("joints");
        for(int j = 0; j < Manual::LEG_COUNT * 3; j++){
            list.add(lroundf(joints[j] * (float)(1800 / M_PI)));
        }
    }

    virtual String getID(){
        return ManualPosePacket::ID;
    }

    /** All 18 angles arrived */
    bool isComplete(){ return complete; }
    void copyTo(Manual::Pose& pose){
        for(int j = 0; j < Manual::LEG_COUNT * 3; j++){
            pose.joints[j] = joints[j];
        }
    }
};

const String ManualPosePacket::ID("manualPose");

#endif
