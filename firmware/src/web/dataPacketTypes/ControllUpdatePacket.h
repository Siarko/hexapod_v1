#ifndef CONTROLL_UPDATE_PACKET_H2S_H
#define CONTROLL_UPDATE_PACKET_H2S_H

#include "../AbstractDataPacket.h"

class ControllUpdatePacket : public AbstractDataPacket{

    private:
    int x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    /** Speed slider, mm/s; 0 = not sent (older remotes) */
    int maxSpeed = 0;
    /** Step height slider, mm; 0 = not sent */
    int stepHeight = 0;
    /** ON/OFF button: stand up / lie down; missing = OFF */
    bool active = false;
    /** Stick mode: the right stick tilts the body (roll / pitch) instead of sideways / height; missing = no */
    bool tilt = false;
    /** 4 LEGS button: the front legs up, walking on four; missing = six legs */
    bool quadruped = false;
    /** DANCE button and the tempo slider (bpm); missing = no dance */
    bool dance = false;
    int tempo = 0;

    public:
    long long timestamp = 0;
    static const String ID;

    void deserialize(JsonVariant variant){
        JsonObject data = variant.as<JsonObject>();
        this->x1 = data["joyLeft"]["x"];
        this->y1 = data["joyLeft"]["y"];
        this->x2 = data["joyRight"]["x"];
        this->y2 = data["joyRight"]["y"];
        this->timestamp = data["time"].as<long long>();
        this->maxSpeed = data["maxSpeed"] | 0;
        this->active = data["active"] | false;
        this->stepHeight = data["stepHeight"] | 0;
        this->tilt = data["tilt"] | false;
        this->quadruped = data["quadruped"] | false;
        this->dance = data["dance"] | false;
        this->tempo = data["tempo"] | 0;
    }

    void serialize(JsonObject object){
        object["joyLeft"]["x"] = this->x1;
        object["joyLeft"]["y"] = this->y1;
        object["joyRight"]["x"] = this->x2;
        object["joyRight"]["y"] = this->y2;
        object["time"] = this->timestamp;
        object["maxSpeed"] = this->maxSpeed;
        object["active"] = this->active;
        object["stepHeight"] = this->stepHeight;
        object["tilt"] = this->tilt;
        object["quadruped"] = this->quadruped;
        object["dance"] = this->dance;
        object["tempo"] = this->tempo;
    }

    virtual String getID(){
        return ControllUpdatePacket::ID;
    }

    int getLeftX(){
        return this->x1;
    }
    int getLeftY(){
        return this->y1;
    }
    int getRightX(){
        return this->x2;
    }
    int getRightY(){
        return this->y2;
    }
    int getStepHeight(){
        return this->stepHeight;
    }
    int getMaxSpeed(){
        return this->maxSpeed;
    }
    bool isActive(){
        return this->active;
    }
    bool isTilt(){
        return this->tilt;
    }
    bool isQuadruped(){
        return this->quadruped;
    }
    bool isDance(){
        return this->dance;
    }
    int getTempo(){
        return this->tempo;
    }
};

#endif