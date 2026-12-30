#include "chassis_righting.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const float upright[] = {0, 0, -1}, inverted[] = {0, 0, 1};
static const float zero[4] = {0};
static float out[6];

static righting_result_t step(righting_state_t *s, unsigned t,
                              const float *g, const float *q)
{
    righting_result_t result = chassis_righting_step(s, t, g, zero, q, zero, zero, out);
    for (unsigned j = 0; j < 6; ++j) {
        assert(isfinite(out[j]));
        assert(fabsf(out[j]) <= (j < 4 ? 22.f : 3.0f));
        if (result >= RIGHTING_TIMEOUT) assert(out[j] == 0.f);
    }
    return result;
}

static void check_assist(int dir, unsigned prior_attempts)
{
    const float g[] = {-0.8f * dir, 0.f, -0.6f};
    const float opposite[] = {-g[0], 0.f, g[2]};
    const float pitch = atan2f(g[0], -g[2]);
    const float goal = dir * (prior_attempts ? 0.95f : 0.70f);
    righting_state_t s = {
        .initialized = 1, .stage = RIGHTING_STAGE_TUCK, .last = 499,
        .pitch_filt = pitch, .tuck_pitch_anchor = pitch, .tuck_quiet_ms = 449,
        .assist_count = prior_attempts, .assist_dir = -dir,
    };
    assert(step(&s, 500, g, zero) == RIGHTING_WORKING);
    assert(s.assist_active && !s.sweeping && s.assist_dir == dir);
    assert(s.assist_count == prior_attempts + 1 && s.assist_push == 0.f);
    for (unsigned side = 0; side < 2; ++side) {
        assert(fabsf(s.assist_center[side] - goal) < 1e-5f);
        assert(dir * (s.ref[2*side] + s.ref[2*side+1]) > 0.f);
    }

    /* At the endpoint, reverse the pitch sign without reaching the catch gate.
     * Both the endpoint and extra torque must retain the original direction. */
    float q[4];
    for (unsigned i = 0; i < 4; ++i)
        q[i] = s.ref[i] = goal + ((i & 1U) ? 0.15f : -0.15f);
    for (unsigned t = 501; t <= 540; ++t) {
        assert(step(&s, t, opposite, q) == RIGHTING_WORKING);
        assert(s.assist_active && s.assist_dir == dir && !s.sweeping);
        assert(fabsf(s.assist_center[0] - goal) < 1e-5f);
        assert(fabsf(s.assist_push - dir * 0.75f) < 1e-5f);
        for (unsigned i = 0; i < 4; ++i) assert(dir * out[i] > 0.f);
    }
    assert(s.pitch_filt * pitch < 0.f);
    assert(step(&s, 541, upright, q) == RIGHTING_WORKING);
    assert(s.stage == RIGHTING_STAGE_SUPPORT && !s.assist_active && s.assist_push == 0.f);
    for (unsigned i = 0; i < 4; ++i) {
        assert(fabsf(s.ref[i] - q[i]) < 1e-5f);
        assert(fabsf(out[i]) < 0.001f);
    }
}

int main(void)
{
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        check_assist(-1, attempt);
        check_assist(+1, attempt);
    }
    righting_state_t s = {0};
    const float split[] = {-0.62f,-0.46f,-0.18f,-0.02f};
    /* Each pair is near nominal, but the legs have not synchronized. */
    for (unsigned t = 0; t <= 100; ++t)
        assert(step(&s,t,upright,split) == RIGHTING_WORKING);
    assert(s.stable_ms == 0);

    /* A pair spanning the encoder wrap must stay on the same revolution. */
    const float wrap[] = {3.13f,-3.13f,3.13f,-3.13f};
    s = (righting_state_t){0};
    step(&s,0,inverted,wrap);
    assert(fabsf(s.ref[1] - s.ref[0]) < 0.03f);
    for (unsigned t = 1; t <= 50; ++t) {
        float prev = s.ref[0];
        assert(step(&s,t,inverted,wrap) == RIGHTING_WORKING);
        assert(fabsf(s.ref[0] - prev) <= 0.00451f);
        assert(out[4] == 0.f && out[5] == 0.f);
    }
    assert(step(&s,61,inverted,wrap) == RIGHTING_TIMEOUT);
    assert(step(&s,62,zero,wrap) == RIGHTING_INVALID);

    /* The left leg leads a negative sweep by one radian. */
    const float lead[] = {-1.f,-1.f,0.f,0.f};
    s = (righting_state_t){0};
    step(&s,0,inverted,lead);
    step(&s,1,inverted,lead);
    assert(s.ref[0] < -1.f && s.ref[2] < 0.f);
    assert(fabsf(s.ref[0] + 1.f) < fabsf(s.ref[2]));

    /* Rocking back through the entry boundary must not reverse the sweep. */
    const float rear[] = {-1.f,0.f,0.f}, rocking[] = {-0.8f,0.f,-0.6f};
    const float back[] = {-0.28f,0.f,-0.96f};
    s = (righting_state_t){0};
    step(&s,0,rear,zero);
    step(&s,1,rocking,zero);
    assert(s.sweeping && s.ref[0] < 0.f);
    step(&s,2,back,zero);
    assert(!s.sweeping);

    /* A jammed pair must trip even if the other leg is free to turn. */
    s = (righting_state_t){0};
    righting_result_t status = RIGHTING_WORKING;
    for (unsigned t = 0; t < 1000 && status == RIGHTING_WORKING; ++t)
        status = step(&s,t,inverted,zero);
    assert(status == RIGHTING_STALLED);
    puts("PASS: righting phase gate, encoder wrap, torque, slew and fault outputs");
}
