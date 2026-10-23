#ifndef TOKEN_INFO_PACKET_H2S_H
#define TOKEN_INFO_PACKET_H2S_H

#include "../AbstractDataPacket.h"

/**
 * Robot -> remote: who holds the control token, as this client sees it (ControlToken::viewFor) - 1 = you,
 * 0 = another client, -1 = nobody. A value made per send; the token itself is web/controlToken.h.
 */
class TokenInfoPacket : public AbstractDataPacket{
    int view;
public:
    static const String ID;

    explicit TokenInfoPacket(int view) : view(view) {}

    virtual void deserialize(JsonVariant variant){}

    virtual void serialize(JsonObject object){
        object["token"] = view;
    }

    virtual String getID(){
        return TokenInfoPacket::ID;
    }
};

const String TokenInfoPacket::ID("tokenInfo");

#endif
