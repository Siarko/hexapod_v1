#ifndef IMU_H2S_H
#define IMU_H2S_H


/* #include <Adafruit_MPU6050.h> */
#include <I2Cdev.h>
#include <MPU6050_6Axis_MotionApps612.h>

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
#include "Wire.h"
#endif

#include "../../math/vector3F.h"
#include <Arduino.h>
#include "../boardConfig.h"



/*
 * Initialised at boot, not used yet. The DMP state below (mpuIntStatus, fifoCount, mpuInterrupt, getAngle,
 * math/vector3F) is kept on purpose for the IMU work (CLAUDE.md item 8: tilt / levelling) - not dead code.
 */
class Imu{

    private:
    const int callibrationSamples = 10;


    //Adafruit_MPU6050 mpu;
    MPU6050 mpu;
    bool dmpReady = false;  // set true if DMP init was successful
    uint8_t mpuIntStatus;   // holds actual interrupt status byte from MPU
    uint8_t devStatus;      // return status after each device operation (0 = success, !0 = error)
    uint16_t packetSize;    // expected DMP packet size (default is 42 bytes)
    uint16_t fifoCount;     // count of all bytes currently in FIFO
    uint8_t fifoBuffer[64];
    
    bool available = false;
    bool dmpState = false;
    static volatile bool mpuInterrupt;     // indicates whether MPU interrupt pin has gone high
    

    public:
    /** One DMP sample: orientation (rad), gravity in the sensor frame (g), acceleration (g, gravity included), rotation (deg/s) */
    struct Sample{
        float yaw, pitch, roll;
        float gravity[3];
        float accel[3];
        float gyro[3];
    };
    /** The newest DMP packet if one came since the last call (false: none new) */
    bool read(Sample& out);

    bool begin(bool calibrate = true);
    /** The raw accelerometer registers and its offsets (diagnostics: imu-probe) */
    void rawAccel(int16_t* accel, int16_t* offsets);
    uint8_t accelRange();
    Vector3F getAngle();
    bool isAvailable();

    static void dmpDataReady();

};



#endif