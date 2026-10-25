#ifndef IMU_LEVEL_STORE_H2S_H
#define IMU_LEVEL_STORE_H2S_H

#include "imuFrame.h"

/** The IMU's level reference in NVS (as the servo calibration, hardware/legConfig.cpp) */
namespace ImuLevelStore {
    /** The stored reference; not valid if none was saved or the data is wrong */
    ImuFrame::Level load();
    /** @return false if it could not be written (read back and compared) */
    bool save(const ImuFrame::Level& level);
}

#endif
