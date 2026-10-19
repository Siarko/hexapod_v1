#ifndef ABSTRACT_DATA_PACKET_H2S_H
#define ABSTRACT_DATA_PACKET_H2S_H

#include <ArduinoJson.h>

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
        // robotState: ~30 slots in walk mode (fields, partsUs, blackbox)
        StaticJsonDocument<JSON_OBJECT_SIZE(48)> jsonDocument;
        jsonDocument["type"] = this->getID();
        JsonObject dataObject = jsonDocument.createNestedObject("data");
        this->serialize(dataObject);
        serializeJson(jsonDocument, jsonString);
        return jsonString;
    }
};

#endif