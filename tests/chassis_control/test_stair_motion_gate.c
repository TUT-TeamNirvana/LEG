#include <assert.h>
#include <math.h>
#include "stair_motion_gate.h"

int main(void)
{
    assert(stair_motion_settled(0.0f, 0.0f));
    assert(stair_motion_settled(0.219f, -1.19f));
    assert(!stair_motion_settled(0.22f, 0.0f));
    assert(!stair_motion_settled(-0.22f, 0.0f));
    assert(!stair_motion_settled(0.0f, 1.2f));
    assert(!stair_motion_settled(0.0f, -1.2f));
    assert(!stair_motion_settled(NAN, 0.0f));
    assert(!stair_motion_settled(0.0f, INFINITY));
    /* Recorded at 116417 ms: the old gate allowed tuck despite rapid pitch. */
    assert(!stair_motion_settled(0.296f, -4.49f));
    /* Recorded at LAND entry: the new RETRACT -> LAND gate must reject it. */
    assert(!stair_motion_settled(-0.534f, 0.33f));
    return 0;
}
