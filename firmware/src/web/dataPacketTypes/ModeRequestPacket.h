#ifndef MODE_REQUEST_PACKET_H2S_H
#define MODE_REQUEST_PACKET_H2S_H

#include "../AbstractDataPacket.h"

/**
 * Remote -> robot: {"type":"setMode","data":{"mode":"walk"|"manual"}} - only from the controlling client
 * (token); BoardMode::Logic::requestMode decides if the switch is allowed. Include in one translation unit
 * only (Hexapod.ino) - it defines ID.
 */
class ModeRequestPacket : public AbstractDataPacket{
    private:
    bool manual = false;
    bool valid = false;

    public:
    static const String ID;

    void deserialize(JsonVariant variant){
        const char* mode = variant["mode"] | "";
        valid = strcmp(mode, "walk") == 0 || strcmp(mode, "manual") == 0;
        manual = strcmp(mode, "manual") == 0;
    }

    void serialize(JsonObject object){
        object["mode"] = manual ? "manual" : "walk";
    }

    virtual String getID(){
        return ModeRequestPacket::ID;
    }

    bool isKnown(){ return valid; }
    bool isManual(){ return manual; }
};

const String ModeRequestPacket::ID("setMode");

#endif
