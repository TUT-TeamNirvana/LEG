#ifndef STAIR_CONTACT_ESTIMATOR_H
#define STAIR_CONTACT_ESTIMATOR_H

#include <math.h>

/* Cross-check is heuristic: agreement is not proof of absolute position. */
static inline int stair_contact_corroborated(int feedback_ok, int loaded,
                                             int liftoff_now, int liftoff_latched,
                                             float skew, float left, float right,
                                             float displacement_difference)
{
    return feedback_ok && loaded && !liftoff_now && !liftoff_latched &&
           isfinite(skew) && isfinite(left) && isfinite(right) &&
           isfinite(displacement_difference) && displacement_difference>=0.f &&
           skew<.12f && fabsf(left)<1.2f && fabsf(right)<1.2f &&
           displacement_difference<.04f;
}

/* Recovery is permitted only after the caller has observed sustained, loaded
 * bilateral agreement. It is bounded and retains a disagreement allowance. */
static inline float stair_contact_uncertainty(float previous, float difference,
                                              float dt_s, int recovery_ready)
{
    if (recovery_ready && difference<.03f)
        return fmaxf(fmaxf(.020f,difference+.010f),previous-.30f*dt_s);
    return fmaxf(previous,fmaxf(.020f,difference));
}
#endif
