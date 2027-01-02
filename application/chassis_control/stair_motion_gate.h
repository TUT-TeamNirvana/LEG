#ifndef STAIR_MOTION_GATE_H
#define STAIR_MOTION_GATE_H

#include <math.h>

/* Commissioning thresholds for advancing the airborne tuck trajectory.
 * These checks do not establish support or provide active balance. */
#define STAIR_MOTION_PITCH_MAX_RAD 0.22f
#define STAIR_MOTION_RATE_MAX_RAD_S 1.20f

static inline int stair_motion_settled(float pitch, float pitch_rate)
{
    return isfinite(pitch) && isfinite(pitch_rate) &&
           fabsf(pitch) < STAIR_MOTION_PITCH_MAX_RAD &&
           fabsf(pitch_rate) < STAIR_MOTION_RATE_MAX_RAD_S;
}

#endif
