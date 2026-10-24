#include "gaitProfile.h"
#ifdef GAIT_PROFILE
#include <stdio.h>

namespace Gait {
namespace Profile {

    void report(void (*out)(const char* line, void* context), void* context){
        State& s = state();
        char line[200];
        double u = unitsPerUs();
        snprintf(line, sizeof(line), "PROFILE ticks %u, slow (> %u us) %u, worst %.0f us, mean %.0f us\n",
                 (unsigned)s.all.ticks, (unsigned)SLOW_US, (unsigned)s.slow.ticks, s.worst.inclusive[TICK] / u,
                 s.all.ticks ? s.all.inclusive[TICK] / u / s.all.ticks : 0.0);
        out(line, context);
        out("PROFILE section          | all: calls   incl   self | slow: calls   incl   self | worst: calls   incl   self\n", context);
        for(int k = 0; k < COUNT; k++){
            if(s.all.calls[k] == 0){
                continue;
            }
            double a = s.all.ticks ? s.all.ticks : 1, w = s.slow.ticks ? s.slow.ticks : 1;
            snprintf(line, sizeof(line), "PROFILE %-16s | %10.1f %6.0f %6.0f | %11.1f %6.0f %6.0f | %12u %6.0f %6.0f\n",
                     name(k), s.all.calls[k] / a, s.all.inclusive[k] / u / a, s.all.self[k] / u / a,
                     s.slow.calls[k] / w, s.slow.inclusive[k] / u / w, s.slow.self[k] / u / w,
                     (unsigned)s.worst.calls[k], s.worst.inclusive[k] / u, s.worst.self[k] / u);
            out(line, context);
        }
    }
}
}
#endif
