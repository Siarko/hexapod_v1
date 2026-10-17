#ifndef TOKEN_INFO_PACKET_H2S_H
#define TOKEN_INFO_PACKET_H2S_H

#include "../AbstractDataPacket.h"

class TokenInfoPacket : public AbstractDataPacket{
    private:
    uint32_t token = 0, requestingUser = 0;
public:
    static const String ID;
    virtual void deserialize(JsonVariant variant){}

    virtual void serialize(JsonObject object){
        if(this->isFree()){
            object["token"] = -1;
        }else if(this->isAuthorized()){
            object["token"] = 1;
        }else{
            object["token"] = 0;
        }
    }

    virtual String getID(){
        return TokenInfoPacket::ID;
    }

    void setRequestingClient(uint32_t id){
        this->requestingUser = id;
    }

    void setToken(uint32_t token){
        this->token = token;
    }

    uint32_t getToken(){
        return this->token;
    }

    bool isFree(){
        return this->getToken() == 0;
    }

    void freeToken(){
        this->setToken(0);
    }

    bool isAuthorized(){
        return this->getToken() == this->requestingUser;
    }
};

const String TokenInfoPacket::ID("tokenInfo");

#endif