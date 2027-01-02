#include <assert.h>
#include <math.h>
#include "stair_landing_gate.h"

int main(void)
{
    assert(stair_landing_advance_allowed(.047f,.017f,.026f,.009f,-.088f,1));
    assert(!stair_landing_advance_allowed(-.024f,.017f,.043f,-.592f,-.695f,1));
    assert(!stair_landing_advance_allowed(.047f,.017f,.026f,-.10f,0.f,1));
    assert(!stair_landing_advance_allowed(.047f,.017f,.026f,0.f,0.f,0));
    assert(!stair_landing_advance_allowed(.047f,.017f,NAN,0.f,0.f,1));
    stair_landing_inputs_t v={.pitch=.01f,.roll=.01f,.pitch_rate=.1f,
        .wheel_x=.08f,.uncertainty=.015f,.displacement_disagreement=.02f,
        .left_load=3.f,.right_load=3.f,.left_speed=.01f,.right_speed=-.01f,
        .body_speed=.01f,.feedback_ok=1};
    assert(stair_landing_checks(&v)==STAIR_LAND_ALL);
    v.wheel_x=-.1077f;
    v.displacement_disagreement=.079f;
    v.left_speed=-.338f; v.right_speed=-.381f; v.body_speed=-.425f;
    v.left_load=2.29f; v.right_load=1.32f;
    uint8_t checks=stair_landing_checks(&v);
    assert(!(checks&STAIR_LAND_POSITION));
    assert(!(checks&STAIR_LAND_SPEED));
    assert(!(checks&STAIR_LAND_LOAD));
    v=(stair_landing_inputs_t){.pitch=0.f,.roll=0.f,.pitch_rate=0.f,
        .wheel_x=.08f,.uncertainty=.015f,.displacement_disagreement=.02f,
        .left_load=3.f,.right_load=3.f,.left_speed=0.f,.right_speed=0.f,
        .body_speed=0.f,.feedback_ok=1};
    v.wheel_x=.030f; assert(!(stair_landing_checks(&v)&STAIR_LAND_POSITION));
    v.wheel_x=.08f; v.displacement_disagreement=.06f;
    assert(!(stair_landing_checks(&v)&STAIR_LAND_POSITION));
    v.displacement_disagreement=.02f; v.left_load=NAN;
    assert(!(stair_landing_checks(&v)&STAIR_LAND_LOAD));
    v.left_load=3.f; v.pitch_rate=INFINITY;
    assert(!(stair_landing_checks(&v)&STAIR_LAND_POSE));
    v.pitch_rate=0.f; v.feedback_ok=0;
    assert(!(stair_landing_checks(&v)&STAIR_LAND_FEEDBACK));
    return 0;
}
