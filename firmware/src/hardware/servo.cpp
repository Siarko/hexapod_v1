#include "servo.h"
#include "servoMath.h"
#include <Arduino.h>
#include <Wire.h>

Adafruit_PWMServoDriver* Servo::PCAPwm = nullptr;
uint8_t Servo::pcaAddress = 0x40;
uint16_t Servo::pcaTicks[16] = {};
uint16_t Servo::pcaPending = 0;
int Servo::internalPinChannel = 0;
std::map<int, int> Servo::internalPins = {};
uint8_t Servo::internalPWMFreq = 0;

void Servo::setPCA(Adafruit_PWMServoDriver* pointer, uint8_t address){
    PCAPwm = pointer;
    pcaAddress = address;
}

void Servo::setInternalPWMFreq(uint8_t frequency){
    Servo::internalPWMFreq = frequency;
}

void Servo::addInternalPwm(uint8_t id, uint8_t pin){
    Servo::internalPins[id] = Servo::internalPinChannel;
    ledcSetup(Servo::internalPinChannel, Servo::internalPWMFreq, 12);
    ledcAttachPin(pin, Servo::internalPinChannel);
    Servo::internalPinChannel++;
}

//write duty cycle to the internal LEDC channel or to the PCA9685
void Servo::writeTicks(int servoId, uint16_t ticks){
    auto internal = Servo::internalPins.find(servoId);
    if(internal != Servo::internalPins.end()){
        ledcWrite(internal->second, ticks);
    }else{
        PCAPwm->setPWM(servoId, 0, ticks);
    }
}

bool Servo::setAngle(int id, float angle){
    // NaN would turn into an arbitrary pulse and slam the servo into its end stop
    if(!isfinite(angle)){
        return false;
    }
    Servo::writeTicks(id, ServoMath::ticks(angle, SERVO_FREQUENCY));
    return ServoMath::isInRange(angle);
}


void Servo::setAngles(const int* ids, const float* angles, int count){
    for(int i = 0; i < count; i++){
        if(!isfinite(angles[i])){
            continue;   // as setAngle: nothing is sent
        }
        uint16_t ticks = ServoMath::ticks(angles[i], SERVO_FREQUENCY);
        int id = ids[i];
        if(internalPins.find(id) != internalPins.end() || id < 0 || id > 15){
            writeTicks(id, ticks);
        }else{
            pcaTicks[id] = ticks;
            pcaPending |= 1 << id;
        }
    }
    // LEDn_ON_L, ON_H, OFF_L, OFF_H for each channel of a run - the same values setPWM(n, 0, ticks) writes
    const uint8_t LED0_ON_L = 0x06;
    int channel = 0;
    while(pcaPending != 0 && channel < 16){
        if(!(pcaPending & (1 << channel))){
            channel++;
            continue;
        }
        Wire.beginTransmission(pcaAddress);
        Wire.write(LED0_ON_L + 4 * channel);
        while(channel < 16 && (pcaPending & (1 << channel))){
            Wire.write(0);
            Wire.write(0);
            Wire.write(pcaTicks[channel] & 0xFF);
            Wire.write(pcaTicks[channel] >> 8);
            pcaPending &= ~(1 << channel);
            channel++;
        }
        Wire.endTransmission();
    }
    pcaPending = 0;
}
