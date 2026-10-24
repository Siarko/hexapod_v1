#include "imu.h"

volatile bool Imu::mpuInterrupt = false;

/** The MPU6050's offsets (x, y, z) before the boot calibration, raw units */
static const int16_t START_GYRO_OFFSET[3] = {28, -5, -4};
static const int16_t START_ACCEL_OFFSET[3] = {-2562, -2210, 624};

bool Imu::begin(bool callibrate)
{
    Wire.begin();
    Wire.setClock(400000); // 400kHz I2C clock. Comment this line if having compilation difficulties
    mpu.initialize();
    
    if((this->available = mpu.testConnection())){
        pinMode(Board::IMU_INTERRUPT_PIN, INPUT);
        this->dmpState = mpu.dmpInitialize();

        // a starting point measured once on this board; CalibrateAccel / CalibrateGyro below find the real ones
        mpu.setXGyroOffset(START_GYRO_OFFSET[0]);
        mpu.setYGyroOffset(START_GYRO_OFFSET[1]);
        mpu.setZGyroOffset(START_GYRO_OFFSET[2]);
        mpu.setXAccelOffset(START_ACCEL_OFFSET[0]);
        mpu.setYAccelOffset(START_ACCEL_OFFSET[1]);
        mpu.setZAccelOffset(START_ACCEL_OFFSET[2]);

        if(this->dmpState == 0){
            mpu.CalibrateAccel(6);
            mpu.CalibrateGyro(6);
            mpu.PrintActiveOffsets();
            mpu.setDMPEnabled(true);
            attachInterrupt(digitalPinToInterrupt(Board::IMU_INTERRUPT_PIN), Imu::dmpDataReady, RISING);
            mpuIntStatus = mpu.getIntStatus();

            // set our DMP Ready flag so the main loop() function knows it's okay to use it
            Serial.print("DMP ready! Waiting for first interrupt...\n");
            dmpReady = true;

            // get expected DMP packet size for later comparison
            packetSize = mpu.dmpGetFIFOPacketSize();
        }else{
            Serial.print("DMP INIT FAILED\n");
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
