#include "imu.h"

volatile bool Imu::mpuInterrupt = false;

/**
 * The sensor samples at 1 kHz / (1 + this), the DMP sends every 2nd packet. Its image integrates the gyro for 200 Hz
 * sampling (the library: "pre configured into the image, can't be modified"): 4. With 9 (50 Hz, 2026-10-25) every angle
 * came out halved - a turn of ~90 deg by hand read 46 deg while the raw gyro integrated to 89, a commanded tilt read 0.5
 * of itself. 100 packets a second: two a control tick, the older one skipped.
 */
static const uint8_t DMP_RATE_DIVISOR = 4;
/** The FIFO holds 1024 bytes - this full, it has overflowed (garbled): reset */
static const uint16_t FIFO_OVERFLOW = 1024 - 64;

/** The MPU6050's offsets (x, y, z): the gyro's a start for the boot calibration, the accelerometer's used as they are */
static const int16_t START_GYRO_OFFSET[3] = {28, -5, -4};
static const int16_t START_ACCEL_OFFSET[3] = {-2562, -2210, 624};

bool Imu::begin(bool callibrate)
{
    Wire.begin();
    Wire.setClock(400000); // 400kHz I2C clock. Comment this line if having compilation difficulties
    mpu.initialize();
    
    if((this->available = mpu.testConnection())){
        pinMode(Board::IMU_INTERRUPT_PIN, INPUT);
        this->dmpState = mpu.dmpInitialize(DMP_RATE_DIVISOR);

        // a starting point measured once on this board; CalibrateAccel / CalibrateGyro below find the real ones
        mpu.setXGyroOffset(START_GYRO_OFFSET[0]);
        mpu.setYGyroOffset(START_GYRO_OFFSET[1]);
        mpu.setZGyroOffset(START_GYRO_OFFSET[2]);
        mpu.setXAccelOffset(START_ACCEL_OFFSET[0]);
        mpu.setYAccelOffset(START_ACCEL_OFFSET[1]);
        mpu.setZAccelOffset(START_ACCEL_OFFSET[2]);

        if(this->dmpState == 0){
            // the gyro's bias only (the robot must be still, not level). Not the library's CalibrateAccel: it aims the
            // z axis at 32768 (2 g at +-2 g, 1 g = 16384) - the accelerometer sat saturated at 32767 and the DMP's
            // levelling saw atan(0.5 sin(tilt)): a held 45 deg drifted to ~20 (user, 2026-10-25). START_ACCEL_OFFSET
            // stays - the calibration found the same x / y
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

bool Imu::read(Sample& out)
{
    if(!dmpReady){
        return false;
    }
    // never waits (the library's GetCurrentFIFOPacket polls the count until a packet being written is whole - 3-5 ms
    // of the 20 ms tick): only the whole packets there now, the newest of them
    uint16_t count = mpu.getFIFOCount();
    if(count >= FIFO_OVERFLOW){
        mpu.resetFIFO();
        return false;
    }
    if(count < packetSize){
        return false;
    }
    // the whole packets in as few reads as fit the buffer (one for the usual two), the newest last
    uint16_t whole = count / packetSize * packetSize;
    uint16_t perRead = sizeof(fifoBuffer) / packetSize * packetSize;
    uint16_t last = 0;
    while(whole > 0){
        uint16_t n = whole < perRead ? whole : perRead;
        mpu.getFIFOBytes(fifoBuffer, (uint8_t)n);
        whole -= n;
        last = n - packetSize;
    }
    if(last > 0){
        memmove(fifoBuffer, fifoBuffer + last, packetSize);
    }
    // the library's conversions (dmpGetQuaternion / Gravity / YawPitchRoll) in float: its atan2 / sqrt are double -
    // software on the ESP32, ~1.8 ms a packet
    const uint8_t* p = fifoBuffer;
    // the quaternion's whole 32 bits (the library uses the upper 16): 2^30 = 1
    auto q32 = [p](int k){
        return (int32_t)(((uint32_t)p[k] << 24) | ((uint32_t)p[k + 1] << 16) | ((uint32_t)p[k + 2] << 8) | p[k + 3])
               / 1073741824.0f;
    };
    float qw = q32(0), qx = q32(4), qy = q32(8), qz = q32(12);
    float gx = 2 * (qx * qz - qw * qy);
    float gy = 2 * (qw * qx + qy * qz);
    float gz = qw * qw - qx * qx - qy * qy + qz * qz;
    out.gravity[0] = gx;
    out.gravity[1] = gy;
    out.gravity[2] = gz;
    out.yaw = atan2f(2 * qx * qy - 2 * qw * qz, 2 * qw * qw + 2 * qx * qx - 1);
    out.pitch = atan2f(gx, sqrtf(gy * gy + gz * gz));
    out.roll = atan2f(gy, gz);
    if(gz < 0){   // upside down, as the library
        out.pitch = (out.pitch > 0 ? PI : -PI) - out.pitch;
    }
    // the packet's acceleration is not used: at rest it reads the int16 limit (clipped) - raw registers if ever needed
    out.accel[0] = out.accel[1] = out.accel[2] = 0;
    // rotation, 16.4 per deg/s (+-2000 deg/s)
    out.gyro[0] = (int16_t)((p[22] << 8) | p[23]) / 16.4f;
    out.gyro[1] = (int16_t)((p[24] << 8) | p[25]) / 16.4f;
    out.gyro[2] = (int16_t)((p[26] << 8) | p[27]) / 16.4f;
    return true;
}

void Imu::rawAccel(int16_t* accel, int16_t* offsets)
{
    mpu.getAcceleration(&accel[0], &accel[1], &accel[2]);
    offsets[0] = mpu.getXAccelOffset();
    offsets[1] = mpu.getYAccelOffset();
    offsets[2] = mpu.getZAccelOffset();
}

uint8_t Imu::accelRange()
{
    return mpu.getFullScaleAccelRange();
}

bool Imu::isAvailable()
{
    return this->available;
}
