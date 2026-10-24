#ifndef GAIT_MATH_H2S_H
#define GAIT_MATH_H2S_H

#include <math.h>

/*
 * Precision of the transcendental functions in the gait code.
 * The Java simulator evaluates them in double (Math.sin etc.) and rounds to float - the native tests
 * define GAIT_DOUBLE_MATH to do the same, so the port can be compared with the Java implementation.
 * The ESP32 FPU is single precision only (double is software and several times slower), so the robot
 * uses float. C++ promotes float * double to double like Java does, so expressions keep their
 * meaning in both modes.
 */
#ifdef GAIT_DOUBLE_MATH
typedef double GaitReal;
#else
typedef float GaitReal;
#endif

namespace GaitMath {
#ifdef GAIT_DOUBLE_MATH
    inline GaitReal sin(GaitReal x){ return ::sin(x); }
    inline GaitReal cos(GaitReal x){ return ::cos(x); }
    inline GaitReal atan2(GaitReal y, GaitReal x){ return ::atan2(y, x); }
    inline GaitReal acos(GaitReal x){ return ::acos(x); }
    inline GaitReal sqrt(GaitReal x){ return ::sqrt(x); }
    inline GaitReal hypot(GaitReal x, GaitReal y){ return ::hypot(x, y); }
#else
    // the f variants explicitly - ::sin(float) may still call the double function
    inline GaitReal sin(GaitReal x){ return sinf(x); }
    inline GaitReal cos(GaitReal x){ return cosf(x); }
    inline GaitReal atan2(GaitReal y, GaitReal x){ return atan2f(y, x); }
    inline GaitReal acos(GaitReal x){ return acosf(x); }
    inline GaitReal sqrt(GaitReal x){ return sqrtf(x); }
    inline GaitReal hypot(GaitReal x, GaitReal y){ return hypotf(x, y); }
#endif

    // Java's Math.min / max exactly (the traces compare bit for bit): NaN wins, -0 is below +0
    inline float minf(float a, float b){
        if(a != a){
            return a;
        }
        if(a == 0 && b == 0){
            return signbit(a) ? a : b;
        }
        return a <= b ? a : b;
    }
    inline float maxf(float a, float b){
        if(a != a){
            return a;
        }
        if(a == 0 && b == 0){
            return signbit(a) ? b : a;
        }
        return a >= b ? a : b;
    }
    inline float clampf(float value, float min, float max){ return maxf(min, minf(max, value)); }
    inline void copy3(const float* from, float* to){
        to[0] = from[0];
        to[1] = from[1];
        to[2] = from[2];
    }
}

#endif
