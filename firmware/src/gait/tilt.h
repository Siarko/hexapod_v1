#ifndef GAIT_TILT_H2S_H
#define GAIT_TILT_H2S_H

#include "gaitMath.h"

namespace Gait {

    /**
     * A body tilt for the level frame <-> body frame step: cosines and sines of roll and pitch, found again only
     * when the angles change (the reach checks use them hundreds of times per tick) - port of
     * pl.siarko.robot.gait.Tilt
     */
    struct Tilt{
        float roll = 0, pitch = 0;
        bool level = true;
        float cr = 1, sr = 0, cp = 1, sp = 0;

        void set(float r, float p){
            if(r == roll && p == pitch){
                return;
            }
            roll = r;
            pitch = p;
            level = r == 0 && p == 0;
            cr = (float)GaitMath::cos(r);
            sr = (float)GaitMath::sin(r);
            cp = (float)GaitMath::cos(p);
            sp = (float)GaitMath::sin(p);
        }
    };
}

#endif
