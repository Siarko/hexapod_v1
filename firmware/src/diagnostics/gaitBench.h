#ifndef GAIT_BENCH_H2S_H
#define GAIT_BENCH_H2S_H

/*
 * gait-bench env: replays the Java trace (firmware/test/test_gait/trace.csv, uploaded to the SD card as
 * /gait/trace.csv with tools/sd.py) through the gait planner on the ESP32 - tick time and how far the
 * float math drifts from Java. Results on the serial port. No servo is driven in this build.
 */
namespace GaitBench {
    void run();
}

#endif
