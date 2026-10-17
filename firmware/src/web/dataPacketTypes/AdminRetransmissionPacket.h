#ifndef ADMIN_RETRANSMISSION_PACKET_H2S_H
#define ADMIN_RETRANSMISSION_PACKET_H2S_H

#include "../AbstractDataPacket.h"

class AdminRetransmissionPacket : public AbstractDataPacket{

    private:
    AbstractDataPacket* encapsulatedPacket;

    public:

    static const String ID;
    virtual void deserialize(JsonVariant variant){}

    virtual void serialize(JsonObject object){
       object["type"] = this->encapsulatedPacket->getID();
       JsonObject encapsulatedDataObject = object.createNestedObject("data");
       this->encapsulatedPacket->serialize(encapsulatedDataObject);
    }

    void encapsulate(AbstractDataPacket* dataPacket){
        this->encapsulatedPacket = dataPacket;
    }

    virtual String getID(){
        return AdminRetransmissionPacket::ID;
    }
};

const String AdminRetransmissionPacket::ID("adminRetransmission");


#endif