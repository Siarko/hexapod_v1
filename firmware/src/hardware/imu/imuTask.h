#ifndef IMU_TASK_H2S_H
#define IMU_TASK_H2S_H

#include "imu.h"

/*
 * The IMU's read on core 0 (2026-10-25): the two DMP packets a tick are ~2.2 ms on the I2C bus - in loop() they came
 * before the planner, walking tilted with LEVEL the tick overran 20 ms. The loop asks for a read at the start of its
 * tick (request) and takes the one finished meanwhile (take): the bus is free while core 1 computes the planner, the
 * servo writes after it find the read done (Wire holds a mutex per transaction - at worst they wait for it). The loop
 * uses the reading one tick later (20 ms older) - levelling, the tip guard and the calibration are much slower.
 * The task is the only user of `imu` after begin().
 */
namespace ImuTask {

    /** After imu.begin(): the task on core 0. @return false: not created (no memory) - the loop reads `imu` itself */
    bool begin(Imu& imu);
    /** The task reads the IMU (begin succeeded) */
    bool isRunning();
    /** Read the IMU now (the loop, at the start of a tick) */
    void request();
    /**
     * The reading finished since the last take: true + it into out, its read time into readUs; false: none new (the
     * read still running, or no packet came)
     */
    bool take(Imu::Sample& out, uint32_t& readUs);
}

#endif
