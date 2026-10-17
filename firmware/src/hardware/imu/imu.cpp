#include "imu.h"
#include <Adafruit_MPU6050.h>

volatile bool Imu::mpuInterrupt = false;

bool Imu::begin(bool callibrate)
{
    Wire.begin();
    Wire.setClock(400000); // 400kHz I2C clock. Comment this line if having compilation difficulties
    mpu.initialize();
    
    if((this->available = mpu.testConnection())){
        pinMode(INTERRUPT_PIN, INPUT);
        this->dmpState = mpu.dmpInitialize();

        mpu.setXGyroOffset(28);
        mpu.setYGyroOffset(-5);
        mpu.setZGyroOffset(-4);
        mpu.setXAccelOffset(-2562);
        mpu.setYAccelOffset(-2210);
        mpu.setZAccelOffset(624);

        if(this->dmpState == 0){
            mpu.CalibrateAccel(6);
            mpu.CalibrateGyro(6);
            mpu.PrintActiveOffsets();
            mpu.setDMPEnabled(true);
            attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), Imu::dmpDataReady, RISING);
            mpuIntStatus = mpu.getIntStatus();

            // set our DMP Ready flag so the main loop() function knows it's okay to use it
            Serial.println(F("DMP ready! Waiting for first interrupt..."));
            dmpReady = true;

            // get expected DMP packet size for later comparison
            packetSize = mpu.dmpGetFIFOPacketSize();
        }else{
            Serial.println("DMP INIT FAILED");
        }
    }
    return dmpReady;
}

void IRAM_ATTR Imu::dmpDataReady(){
    mpuInterrupt = true;
}


Vector3F Imu::getAngle()
{
    if(!dmpReady){ return Vector3F(); }

    if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
        Quaternion q;
        VectorFloat gravity;
        float ypr[3];

        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
        return Vector3F((float)(ypr[1]*180/PI), (float)(ypr[2]*180/PI), (float)(ypr[0]*180/PI));
    }else{
        return Vector3F();
    }
}

bool Imu::isAvailable()
{
    return this->available;
}
