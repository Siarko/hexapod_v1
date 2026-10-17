#ifndef ABSTRACT_DATA_PACKET_H2S_H
#define ABSTRACT_DATA_PACKET_H2S_H

#include <ArduinoJson-v6.19.4.h>

class AbstractDataPacket{
private:
    bool valid;

    void setValid(bool flag){
        this->valid = flag;
    }
public:
    virtual void deserialize(JsonVariant variant) = 0;
    virtual void serialize(JsonObject object) = 0;
    virtual String getID() = 0;
    
    bool isValid(){
        return this->valid;
    }

    String createJson(){
        String jsonString;
        StaticJsonDocument<JSON_OBJECT_SIZE(20)> jsonDocument;
        jsonDocument["type"] = this->getID();
        JsonObject dataObject = jsonDocument.createNestedObject("data");
        this->serialize(dataObject);
        serializeJson(jsonDocument, jsonString);
        return jsonString;
    }
};

#endif