#include "servo.h"
#include "servoMath.h"
#include <Arduino.h>
#include <Wire.h>

Adafruit_PWMServoDriver* Servo::PCAPwm = nullptr;
uint8_t Servo::pcaAddress = Board::PCA_ADDRESS;
uint16_t Servo::pcaTicks[16] = {};
uint16_t Servo::pcaPending = 0;
int Servo::internalPinChannel = 0;
int8_t Servo::ledcChannel[Servo::MAX_SERVO_ID] = {
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
uint8_t Servo::internalPWMFreq = 0;

void Servo::setPCA(Adafruit_PWMServoDriver* pointer, uint8_t address){
    PCAPwm = pointer;
    pcaAddress = address;
}

void Servo::setInternalPWMFreq(uint8_t frequency){
    Servo::internalPWMFreq = frequency;
}

void Servo::addInternalPwm(uint8_t id, uint8_t pin){
    if(id >= MAX_SERVO_ID){
        return;
    }
    Servo::ledcChannel[id] = Servo::internalPinChannel;
    ledcSetup(Servo::internalPinChannel, Servo::internalPWMFreq, 12);
    ledcAttachPin(pin, Servo::internalPinChannel);
    Servo::internalPinChannel++;
}


void Servo::release(){
    // ALL_LED_OFF_H: bit 4 = full off, written to every channel's LEDn_OFF_H at once
    const uint8_t ALL_LED_OFF_H = 0xFD;
    const uint8_t FULL_OFF = 0x10;
    Wire.beginTransmission(pcaAddress);
    Wire.write(ALL_LED_OFF_H);
    Wire.write(FULL_OFF);
    Wire.endTransmission();
    for(int id = 0; id < MAX_SERVO_ID; id++){
        if(ledcChannel[id] >= 0){
            ledcWrite(ledcChannel[id], 0);
        }
    }
    pcaPending = 0;
}

void Servo::setAngles(const int* ids, const float* angles, int count){
    for(int i = 0; i < count; i++){
        int id = ids[i];
        // NaN would turn into an arbitrary pulse and slam the servo into its end stop
        if(!isfinite(angles[i]) || id < 0 || id >= MAX_SERVO_ID){
            continue;
        }
        uint16_t ticks = ServoMath::ticks(angles[i], Board::SERVO_FREQUENCY_HZ);
        if(ledcChannel[id] >= 0){
            ledcWrite(ledcChannel[id], ticks);
        }else if(id < 16){
            pcaTicks[id] = ticks;
            pcaPending |= 1 << id;
        }   // above 15 without an internal PWM: no such servo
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
