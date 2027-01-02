#ifndef STAIR_SUPPORT_GATE_H
#define STAIR_SUPPORT_GATE_H

#include <math.h>

/* Evaluate continuously in both CONTACT and SUPPORT; no latched substitute
 * for current position or bilateral support is accepted. */
static inline int stair_support_ready(int transfer, float margin,
                                      float uncertainty, float ba_gap)
{
    return transfer && isfinite(margin) && isfinite(uncertainty) &&
           isfinite(ba_gap) && uncertainty>=0.f &&
           margin>uncertainty+.003f && ba_gap<.035f;
}
#endif
