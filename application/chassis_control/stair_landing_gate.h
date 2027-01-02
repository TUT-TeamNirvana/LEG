#ifndef STAIR_LANDING_GATE_H
#define STAIR_LANDING_GATE_H

#include <math.h>
#include <stdint.h>

/* Conservative commissioning estimates, not direct tire-contact sensing. */
enum {
    STAIR_LAND_POSE = 1U, STAIR_LAND_POSITION = 2U,
    STAIR_LAND_LOAD = 4U, STAIR_LAND_SPEED = 8U,
    STAIR_LAND_FEEDBACK = 16U, STAIR_LAND_ALL = 31U
};
typedef struct {
    float pitch, roll, pitch_rate;
    float wheel_x, uncertainty, displacement_disagreement;
    float left_load, right_load, left_speed, right_speed, body_speed;
    int feedback_ok;
} stair_landing_inputs_t;

/* Pause extension near the estimated edge or during backward motion. This
 * prevents further commanded extension; it does not brake or hold the body. */
static inline int stair_landing_advance_allowed(float wheel_x, float uncertainty,
                                               float disagreement, float left_speed,
                                               float right_speed, int motion_valid)
{
    return motion_valid && isfinite(wheel_x) && isfinite(uncertainty) &&
           isfinite(disagreement) && isfinite(left_speed) && isfinite(right_speed) &&
           uncertainty>=0.f && uncertainty<=.04f && disagreement<.06f &&
           wheel_x-uncertainty>.015f && left_speed>-.10f && right_speed>-.10f;
}

static inline uint8_t stair_landing_checks(const stair_landing_inputs_t *v)
{
    uint8_t mask=0U;
    if (isfinite(v->pitch) && isfinite(v->roll) && isfinite(v->pitch_rate) &&
        fabsf(v->pitch)<.075f && fabsf(v->roll)<.12f && fabsf(v->pitch_rate)<.6f)
        mask|=STAIR_LAND_POSE;
    if (isfinite(v->wheel_x) && isfinite(v->uncertainty) &&
        isfinite(v->displacement_disagreement) && v->uncertainty>=0.f &&
        v->uncertainty<=.04f && v->displacement_disagreement<.06f &&
        v->wheel_x-v->uncertainty>.015f)
        mask|=STAIR_LAND_POSITION;
    if (isfinite(v->left_load) && isfinite(v->right_load) &&
        v->left_load>2.f && v->right_load>2.f)
        mask|=STAIR_LAND_LOAD;
    if (isfinite(v->left_speed) && isfinite(v->right_speed) && isfinite(v->body_speed) &&
        fabsf(v->left_speed)<.08f && fabsf(v->right_speed)<.08f && fabsf(v->body_speed)<.08f)
        mask|=STAIR_LAND_SPEED;
    if (v->feedback_ok) mask|=STAIR_LAND_FEEDBACK;
    return mask;
}
#endif
