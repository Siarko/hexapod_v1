#ifndef MODE_REQUEST_PACKET_H2S_H
#define MODE_REQUEST_PACKET_H2S_H

#include "../AbstractDataPacket.h"
#include "../../diagnostics/boardMode.h"

/**
 * Remote -> robot: {"type":"setMode","data":{"mode":"walk"|"manual"|"menu"}} - only from the controlling client
 * (token); BoardMode::Logic::requestMode decides if the switch is allowed. Include in one translation unit
 * only (web/network.cpp) - it defines ID.
 */
class ModeRequestPacket : public AbstractDataPacket{
    private:
    BoardMode::Mode target = BoardMode::MENU;
    bool valid = false;

    public:
    static const String ID;

    void deserialize(JsonVariant variant){
        const char* mode = variant["mode"] | "";
        valid = true;
        if(strcmp(mode, "walk") == 0){
            target = BoardMode::WALK;
        }else if(strcmp(mode, "manual") == 0){
            target = BoardMode::MANUAL;
        }else if(strcmp(mode, "menu") == 0){
            target = BoardMode::MENU;
        }else{
            valid = false;
        }
    }

    void serialize(JsonObject object){
        object["mode"] = target == BoardMode::MANUAL ? "manual" : target == BoardMode::MENU ? "menu" : "walk";
    }

    virtual String getID(){
        return ModeRequestPacket::ID;
    }

    bool isKnown(){ return valid; }
    BoardMode::Mode getTarget(){ return target; }
};

const String ModeRequestPacket::ID("setMode");

#endif
