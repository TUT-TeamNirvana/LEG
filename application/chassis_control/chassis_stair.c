#include "chassis_stair.h"
#include "stair_motion_gate.h"
#include "stair_landing_gate.h"
#include "stair_contact_estimator.h"
#include "stair_support_gate.h"
#include "chassis_motor_output.h"
#include "chassis_rl_controller.h"
#include "chassis_rl_shadow.h"
#include "wheel_drive.h"
#include "ClimbKNN.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

/* SolidWorks 10mm, axes forward/up. All lengths in metres, angles in radians.
 * Geometry limits apply to the differential stroke, not common hip rotation. */
#define LONG_M      0.320f
#define SHORT_M     0.210f
#define RADIUS_M    0.0635f
#define BACK_SWING  1.65f
#define REAR_LIFT_RAD 1.72f
/* Two-second medians in manual_20270101_211519.csv, left/right. */
static const float tuck_length[2]={0.119323f,0.110429f};
static const float tuck_angle[2]={1.334886f,1.324470f};
#define REAR_READY_MAX_RAD 1.81f
#define REAR_LIFT_MS 60U
#define COM_MARGIN_M 0.080f
#define SHORT_WHEEL_MARGIN_M 0.015f
#define SWING_SHORT_M 0.270f
#define SWING_TUCK_MS 300U
#define STAIR_PUSH_NM 0.90f
#define CONTACT_PREDICT_S 0.040f
#define CONTACT_WHEEL_MAX_NM 1.10f
#define HALF_PI_F   1.57079633f
#define TWO_PI_F    6.28318531f
#define APPROACH_H  0.390f
#define LOCAL_HEIGHT 0.385f /* Body height command. Arming uses measured leg lengths. */
#define STAIR_CONTACT_MS 400U
#define STAIR_SWING_MS   800U
#define STAIR_RETRACT_MS 400U
#define STAIR_LAND_MS    600U
#define STAIR_JOINT_KP   60.0f
#define STAIR_JOINT_KD   1.8f
#define MAX_TAU_NM  22.0f
#define MAX_RATE_NM_MS 0.40f

volatile stair_diag_t g_stair = {.drive_enabled=CHASSIS_STAIR_DRIVE_ENABLE};
typedef struct {
    stair_stage_t stage;
    uint32_t start, last, stable, armed_since, impact_since;
    uint8_t previous_run, selector, settling, extending, detecting;
    float from_l, from_a, speed, tau[4];
    float contact_pitch, preload[2], edge_offset;
    uint32_t contact_start;
    float contact_angle, contact_length;
    float raw_forward, raw_speed, motion_speed, swing_bias[2];
    float wheel_cx, hip0_x, prev_angle, prev_hip_rel;
    float wheel_c_speed, hip_speed, hold_blend;
    float position_uncertainty;
    uint32_t progress_ms, velocity_good_ms, capture_good_ms, liftoff_ms;
    uint8_t velocity_latched, capture_latched, wheel_anchored, wheel_liftoff;
    uint32_t retract_ms, land_progress_ms;
    float tuck_asymmetry; /* Blend measured side offsets in and back out. */
    uint32_t swing_tuck_ms;
    uint32_t output_ms;
    uint32_t held_since, run_since, blocked_since;
    uint32_t stall_since, fast_since, forward_seen;
    uint8_t stall_pending, fast_pending, recent_forward;
    int8_t gesture;
    uint8_t centered, ready_neutral, blocked;
} stair_context_t;
static stair_context_t st;

static float clip(float x,float bound)
{
    return fminf(bound,fmaxf(-bound,x));
}
static void enter(stair_stage_t stage,uint32_t now)
{
    st.stage=stage;
    st.start=now;
    st.settling=0;
    st.from_l=g_stair.length_ref;
    st.from_a=g_stair.angle_ref;
    g_stair.stage=stage;
    g_stair.elapsed_ms=0;
}
static stair_output_t fail(stair_fault_t why)
{
    g_stair.push_nm=g_stair.contact_wheel_nm=0.f;
    g_stair.bias_nm[0]=g_stair.bias_nm[1]=0.f;
    g_stair.retain[0]=g_stair.retain[1]=0.f;
    g_stair.retract_allowed=0U;
    g_stair.swing_tuck_allowed=0U;
    st.stage=STAIR_FAULT;
    g_stair.stage=STAIR_FAULT;
    g_stair.fault=why;
    return STAIR_INHIBIT;
}
static int stable(int ok,uint32_t now,uint32_t delay)
{
    if (!ok) st.settling=0;
    else if (!st.settling) {st.stable=now; st.settling=1;}
    return st.settling && now-st.stable>=delay;
}
static float ease(uint32_t elapsed,uint32_t duration)
{
    float t=fminf(1.f,(float)elapsed/duration);
    return t*t*t*(10.f+t*(-15.f+6.f*t));
}
/* Height of the lowest body surface below the hip near level. The guide
 * plate takes over from the bottom panel at positive pitch. */
static float drop(float p)
{
    return fmaxf(.086933f+.109f*fabsf(p),.257741f*sinf(p)+.079178f*cosf(p));
}

static void level_drive(uint32_t ms,uint32_t dt,float angle,float pitch,float rate,int hold)
{
    float u=ease(st.progress_ms,300U);
    float goal=st.contact_angle+(g_stair.lean_angle-st.contact_angle)*u;
    /* Smooth hold transition over ~100 ms to avoid step jumps in angle_ref. */
    float target_blend=hold ? 1.f : 0.f;
    st.hold_blend+=clip(target_blend-st.hold_blend,0.01f*dt);
    float lead=0.16f*(1.f-st.hold_blend);
    /* Follow measured leg angle smoothly during fast nose-down entry so the
     * reference does not lag behind body momentum and trip world_error_rad. */
    float follow=(pitch>.10f && angle>goal) ? angle : goal;
    float advance=fmaxf(g_stair.angle_ref,fminf(follow,angle+lead));
    float desired=advance*(1.f-st.hold_blend)+g_stair.angle_ref*st.hold_blend;
    float max_step=(pitch>.10f ? 0.004f : 0.002f)*dt;
    g_stair.angle_ref+=clip(desired-g_stair.angle_ref,max_step);
    g_stair.hold_ref=hold;
    if (!hold && st.hold_blend<0.5f && st.progress_ms<300U) {
        float rate_scale=(pitch>.08f || st.hip_speed>.45f) ? 1.4f : 1.0f;
        uint32_t step=(uint32_t)(dt*rate_scale+0.5f);
        st.progress_ms=(uint32_t)fminf(300.f,(float)(st.progress_ms+step));
    }
    g_stair.reference_progress=(float)st.progress_ms/300.f;
    g_stair.length_ref=st.contact_length;
    g_stair.pitch_ref=0.f;
    g_stair.pitch_rate_ref=0.f;
    /* IK uses angle_ref - pitch_used. Compensate incrementally relative to
     * the decaying entry pitch with wider headroom so fast nose-down impacts
     * do not saturate on tick 1. Freeze once wheel liftoff is detected. */
    if (!st.wheel_liftoff) {
        float p_err=pitch-st.contact_pitch*(1.f-u);
        float used=st.contact_pitch*(1.f-u)-clip(p_err+.065f*rate,.14f);
        g_stair.pitch_used+=clip(used-g_stair.pitch_used,.0015f*dt);
    }
    g_stair.capture_phase=hold || goal>angle+.16f ? CAPTURE_BRAKE :
        g_stair.transferred ? CAPTURE_SETTLE : CAPTURE_LEAN;
    float ramp=fminf(1.f,ms/25.f);
    float drive=(st.capture_latched || st.wheel_liftoff) ? 0.f : 1.f;
    g_stair.capture_drive+=clip(drive-g_stair.capture_drive,.02f*dt);
    g_stair.push_nm=ramp*STAIR_PUSH_NM*g_stair.capture_drive;
    g_stair.contact_wheel_nm=g_stair.capture_drive*ramp*fminf(CONTACT_WHEEL_MAX_NM,
        STAIR_PUSH_NM+fmaxf(0.f,.20f*rate+1.2f*g_stair.pitch_pred));
    /* Calibrated 320 mm radial lever 0.110 m x 35 N per leg. Start
     * from the actual RL differential; final motor slew is still limited. */
    float keep=1.f-ease(ms,25U);
    for (unsigned k=0;k<2;k++) {
        g_stair.retain[k]=keep;
        g_stair.bias_nm[k]=keep*st.preload[k]+(1.f-keep)*
            (k ? 1.f : -1.f)*3.85f*cosf(g_stair.angle_ref);
    }
}
static void reset(chassis_move_t *m)
{
    if (m->chassis_state==CLIMB_THE_STAIRS) m->chassis_state=ZERO_FORCE;
    m->ClimbFlag=0.f;
    m->chassis_climb_stage=FALL_DOWN;
    st=(stair_context_t){0};
    g_stair=(stair_diag_t){.drive_enabled=CHASSIS_STAIR_DRIVE_ENABLE};
    impact_detector_init();
}
static void start_attempt(uint8_t selector,uint32_t now)
{
    st.selector=selector;
    g_stair.step_cm=selector==3U ? 20U : 15U;
    g_stair.land_angle=1.39f;
    enter(STAIR_APPROACH,now);
}

/* Keep the original four feature definitions paired with their trained centroids.
 * The independent speed/deceleration guards use physical wheel averages. */
static int impact(chassis_move_t *m,const INS_data_t *imu,uint32_t now)
{
    const state_t *s=&m->Leg_State;
    float left=-m->Wheel_Left.chassis_motor_measure->speed_rads*RADIUS_M;
    float right=m->Wheel_Right.chassis_motor_measure->speed_rads*RADIUS_M;
    float speed=0.5f*(left+right);
    g_stair.speed_mps=speed;
    g_stair.wheel_mps[0]=left;
    g_stair.wheel_mps[1]=right;
    /* Torque is CAN current feedback converted to Nm, forward positive. */
    g_stair.wheel_nm[0]=-m->Wheel_Left.chassis_motor_measure->Torque;
    g_stair.wheel_nm[1]= m->Wheel_Right.chassis_motor_measure->Torque;
    g_stair.approach_cmd=m->vx_set;
    g_stair.filtered_speed=st.speed;
    g_stair.impact_ms=0;
    if (!isfinite(s->kf_dx) || !isfinite(s->wheel_dx) || !isfinite(s->wheel_dx_Gap) ||
        !isfinite(speed) || !isfinite(imu->ax)) {
        impact_detector_init();
        st.recent_forward=st.extending=st.detecting=g_stair.armed=g_stair.detecting=0;
        return 0;
    }
    impact_detector_update(s->kf_dx,s->wheel_dx,s->kf_dx-s->wheel_dx,s->wheel_dx_Gap);
    m->ClimbFlag=impact_get_confidence();
    g_stair.confidence=m->ClimbFlag;
    /* Use the donor local window independently of the policy height command. */
    double min_l=g_stair.local_test?0.295:0.310;
    int extended=m->Left_Leg.leg_L>min_l && m->Left_Leg.leg_L<.330 &&
                 m->Right_Leg.leg_L>min_l && m->Right_Leg.leg_L<.330 &&
                 fabs(m->Left_Leg.leg_L-m->Right_Leg.leg_L)<.025 &&
                 (g_stair.local_test || m->vx_set>=0.2f) && fabsf(imu->angle_roll)<0.12f;
    if (!extended) st.extending=0;
    else if (!st.extending) {st.extending=1; st.armed_since=now;}
    g_stair.armed=st.extending && now-st.armed_since>=400U;
    /* Require real forward travel before accepting the more sensitive gates.
     * Never carry motion history across disarming, cancellation or a reversal. */
    int approaching=g_stair.armed && m->vx_set>=0.2f &&
                    (!g_stair.local_test || g_stair.moving);
    if (!approaching || speed < -STAIR_STALL_WHEEL_MPS) {
        st.recent_forward=0;
    } else if (left>STAIR_APPROACH_MIN_MPS && right>STAIR_APPROACH_MIN_MPS &&
               s->kf_dx>STAIR_APPROACH_MIN_MPS) {
        st.forward_seen=now;
        st.recent_forward=1;
    } else if (now-st.forward_seen>STAIR_APPROACH_MEMORY_MS) {
        st.recent_forward=0;
    }
    int strong=m->ClimbFlag<0.75f && imu->ax < -1.5f && st.speed>0.2f;
    int decelerating=st.recent_forward && m->ClimbFlag<STAIR_KNN_CONF_MAX &&
                     imu->ax < -STAIR_DECEL_MPS2 && st.speed>STAIR_KNN_MIN_MPS &&
                     speed>=0.f && st.speed-speed>0.06f;
    int hit=approaching && st.speed<1.2f && fabsf(left-right)<0.6f &&
            (strong || decelerating);
    if (!hit) {
        st.detecting=0;
        st.speed+=0.04f*(speed-st.speed);
    } else if (!st.detecting) {st.impact_since=now; st.detecting=1;}
    g_stair.detecting=st.detecting;
    if (st.detecting) g_stair.impact_ms=(uint16_t)(now-st.impact_since);
    return st.detecting && now-st.impact_since>=STAIR_KNN_HOLD_MS;
}

/* Use the same wheel snapshot and arming checks as impact(). Mask bits
 * correspond to the seven ST02 CSV columns. */
static int detect_stall(const chassis_move_t *m,float ax,uint32_t now)
{
    uint8_t mask=0;
    /* CAN arming already requires continuous forward command. Local arming
     * precedes motion, so its start delay runs from the actual drive request. */
    uint32_t forward_since=g_stair.local_test ? st.run_since : st.armed_since;
    if (g_stair.armed && (!g_stair.local_test || g_stair.moving) &&
        now-forward_since>=STAIR_STALL_START_MS) mask|=1U;
    if (isfinite(g_stair.approach_cmd) && g_stair.approach_cmd>=STAIR_STALL_CMD_MPS) mask|=2U;
    if (fabsf(g_stair.wheel_mps[0])<STAIR_STALL_WHEEL_MPS) mask|=4U;
    if (fabsf(g_stair.wheel_mps[1])<STAIR_STALL_WHEEL_MPS) mask|=8U;
    if (fabs(m->Leg_State.kf_dx)<STAIR_STALL_BODY_MPS) mask|=16U;
    float tl=g_stair.wheel_nm[0],tr=g_stair.wheel_nm[1];
    if (isfinite(tl) && tl>=STAIR_STALL_TORQUE_NM) mask|=32U;
    if (isfinite(tr) && tr>=STAIR_STALL_TORQUE_NM) mask|=64U;
    g_stair.stall_mask=mask;
    /* Static obstruction: keep both individual load checks, even when
     * starting against a step without a preceding impact. */
    int steady=mask==0x7fU;
    if (steady && !st.stall_pending) st.stall_since=now;
    st.stall_pending=steady;
    g_stair.stall_ms=steady ? (uint16_t)(now-st.stall_since) : 0U;

    /* RL can brake one wheel while driving the other. The signed mean
     * removes differential torque; pure yaw or net braking cannot qualify.
     * Bits 0..3 require readiness, command and BOTH slow wheels. */
    int fast=(mask&0x0fU)==0x0fU && st.recent_forward &&
             ax < -STAIR_DECEL_MPS2 && fabs(m->Leg_State.kf_dx)<STAIR_FAST_BODY_MPS &&
             isfinite(tl) && isfinite(tr) && 0.5f*(tl+tr)>=STAIR_STALL_TORQUE_NM;
    if (fast && !st.fast_pending) st.fast_since=now;
    st.fast_pending=fast;
    uint32_t fast_ms=fast ? now-st.fast_since : 0U;
    g_stair.fast_stall_ms=(uint8_t)(fast_ms>255U ? 255U : fast_ms);
    g_stair.stall_candidate=steady || fast;
    return g_stair.stall_ms>=STAIR_STALL_HOLD_MS || fast_ms>=STAIR_FAST_HOLD_MS;
}

/* Relative joint effort is only a load proxy, not a measured contact force. */
static float effort(const joint_motor_t *a,const joint_motor_t *b)
{
    return fabsf(a->chassis_motor_measure->Torque-b->chassis_motor_measure->Torque);
}

/* -1 = CH2 left observation, +1 = validated right UP -> MID action.
 * Only the observation gesture needs a prior neutral sample in UP. */
static int local_start(chassis_move_t *m,float roll,int active,uint32_t now)
{
    const int action=chassis_selected_stair_action;
    if (action && st.gesture<0) {
        /* Do not convert a pending observation into a powered action. */
        st.centered=0;
        return 0;
    }
    if (!active || g_chassis_rl_ctrl.ramp_scale<1.f || !chassis_motors_ready()) {
        st.centered=0;st.gesture=0;
        return 0;
    }
    if (!action && roll==0.f) {
        st.centered=1;st.gesture=0;return 0;
    }
    if (!action && (!st.centered || !(roll<=-.22f))) {st.gesture=0;return 0;}
    int dir=action ? 1 : -1;
    if (dir!=st.gesture) {st.gesture=dir;st.held_since=now;return 0;}
    if (now-st.held_since<STAIR_LOCAL_HOLD_MS) return 0;
    float entry_vx=m->vx_set;
    uint8_t entry_flags=(m->vx_set!=0.f ? 1U : 0U) | (m->wz_set!=0.f ? 2U : 0U) |
        (fabsf(m->Wheel_Left.chassis_motor_measure->speed_rads*RADIUS_M)>=.12f ? 4U : 0U) |
        (fabsf(m->Wheel_Right.chassis_motor_measure->speed_rads*RADIUS_M)>=.12f ? 8U : 0U);
    reset(m);
    g_stair.entry_vx=entry_vx;
    g_stair.entry_flags=entry_flags;
    st.gesture=dir;
    g_stair.local_test=1;
    g_stair.drive_enabled=dir>0;
    start_attempt(3U,now);
    st.last=now;
    return 1;
}

static stair_output_t stop_approach(chassis_move_t *m,stair_fault_t why,uint32_t now)
{
    m->vx_set=m->wz_set=0.f;
    m->L_set=m->Left_Leg.leg_L_set=m->Right_Leg.leg_L_set=RL_DEFAULT_HEIGHT_M;
    g_stair.fault=why;
    g_stair.moving=0;
    enter(STAIR_DONE,now);
    return STAIR_PASS;
}

stair_output_t chassis_stair_prepare(chassis_move_t *m,const TwoBoardControlGimbal_t *cmd,
                                     uint32_t now)
{
    if (chassis_selected_source==CHASSIS_INPUT_OFF || m->chassis_mode==CHASSIS_ZERO_FORCE) {
        if (st.stage!=STAIR_IDLE || st.previous_run || st.centered || st.gesture) reset(m);
        return STAIR_PASS;
    }
    if (st.stage==STAIR_FAULT) return STAIR_INHIBIT;
    int can=chassis_selected_source==CHASSIS_INPUT_CAN && m->chassis_mode==CHASSIS_RL_CONTROL;
    int local=chassis_selected_source==CHASSIS_INPUT_LOCAL && m->chassis_mode==CHASSIS_RL_CONTROL;
    int active=(can || local) && chassis_rl_controller_phase()==RL_PHASE_ACTIVE &&
               !chassis_rl_shadow_is_jumping();
    int request=can && cmd->mode==7U && (cmd->legL_mode==1U || cmd->legL_mode==3U);
    if (st.stage==STAIR_IDLE) {
        if (local) {
            st.previous_run=0;
            if (!local_start(m,cmd->roll_set,active,now)) {
                return STAIR_PASS;
            }
        } else {
            st.centered=0;st.gesture=0;
            int edge=st.previous_run && request && active;
            st.previous_run=active && (cmd->mode==1U || cmd->mode==2U);
            if (!edge) return STAIR_PASS; /* zero-force -> 7 remains righting */
            start_attempt(cmd->legL_mode,now);
            st.last=now;
        }
    }
    if (g_stair.local_test) {
        if (!local) return fail(STAIR_CANCEL);
        if (st.stage==STAIR_DONE) {
            int neutral=cmd->roll_set==0.f && m->vx_set==0.f && m->wz_set==0.f;
            m->vx_set=m->wz_set=0.f;
            m->L_set=m->Left_Leg.leg_L_set=m->Right_Leg.leg_L_set=RL_DEFAULT_HEIGHT_M;
            if (neutral && !chassis_selected_stair_action) reset(m);
            return STAIR_PASS;
        }
        int held=st.gesture>0 ? chassis_selected_stair_action :
                 (!chassis_selected_stair_action && cmd->roll_set<=-.12f);
        if (!held || (st.stage!=STAIR_APPROACH && m->wz_set!=0.f) || m->vx_set<0.f) {
            if (st.stage==STAIR_APPROACH) return stop_approach(m,STAIR_CANCEL,now);
            return fail(STAIR_CANCEL);
        }
    } else if (!request || st.selector!=cmd->legL_mode) {
        if (st.stage>=STAIR_CONTACT && st.stage<=STAIR_RECOVER) return fail(STAIR_CANCEL);
        reset(m);
        st.previous_run=can && active && (cmd->mode==1U || cmd->mode==2U);
        return STAIR_PASS;
    }
    if (st.stage==STAIR_DONE) {
        if (CHASSIS_STAIR_DRIVE_ENABLE) {
            m->vx_set=m->wz_set=0.f;
            m->L_set=m->Left_Leg.leg_L_set=m->Right_Leg.leg_L_set=RL_DEFAULT_HEIGHT_M;
        }
        return STAIR_PASS;
    }
    uint32_t elapsed=now-st.start,dt=now-st.last;
    st.last=now;
    g_stair.elapsed_ms=elapsed;
    if (st.stage==STAIR_RECOVER) {
        m->vx_set=m->wz_set=0.f;
        m->L_set=RL_DEFAULT_HEIGHT_M;
        if (chassis_rl_controller_phase()==RL_PHASE_TRIP) return fail(STAIR_RL_TRIP);
        if (active) {m->chassis_state=STANDING; enter(STAIR_DONE,now);}
        return STAIR_PASS;
    }
    INS_data_t imu={0};
    Leg_state_t *l=&m->Left_Leg,*r=&m->Right_Leg;
    /* STAIR_FEEDBACK abort on IMU/motor/model/non-finite checks disabled per user request. */
    uint8_t imu_ok=INS_balance_read(&imu);
    float p=-imu.angle_pitch;
    g_stair.pitch_pred=p-CONTACT_PREDICT_S*imu.wy;
    if (st.stage!=STAIR_CONTACT && st.stage!=STAIR_SUPPORT && st.stage!=STAIR_SWING) {
        g_stair.pitch_used=p;
        g_stair.pitch_ref=st.stage==STAIR_APPROACH ? p : 0.f;
        g_stair.pitch_rate_ref=0.f;
        g_stair.capture_phase=CAPTURE_OFF;
    }
    float al=remainderf(p+(float)l->leg_phi0+HALF_PI_F,TWO_PI_F);
    float ar=remainderf(p-(float)r->leg_phi0-HALF_PI_F,TWO_PI_F);
    float a=0.5f*(al+ar),len=0.5f*(l->leg_L+r->leg_L);
    g_stair.pitch_down=p;
    g_stair.left_angle=al;
    g_stair.right_angle=ar;
    if (st.stage==STAIR_APPROACH) {
        if (g_stair.local_test) {
            float forward=m->vx_set;
            m->L_set=l->leg_L_set=r->leg_L_set=LOCAL_HEIGHT;
            m->vx_set=m->wz_set=0.f;
            if (g_stair.armed) st.ready_neutral=1;
            if (!g_stair.armed) st.ready_neutral=0;
            if (!g_stair.moving && st.ready_neutral && forward>=.2f) {
                g_stair.moving=1;st.run_since=now;
            }
            if (g_stair.moving) {
                if (forward<.2f) return stop_approach(m,STAIR_CANCEL,now);
                if (now-st.run_since>=STAIR_LOCAL_RUN_MS) return stop_approach(m,STAIR_TIMEOUT,now);
                m->vx_set=fminf(forward,STAIR_LOCAL_VMAX_MPS);
            }
        } else if (CHASSIS_STAIR_DRIVE_ENABLE) {
            m->L_set=l->leg_L_set=r->leg_L_set=APPROACH_H;
            m->vx_set=clip(m->vx_set,STAIR_LOCAL_VMAX_MPS);
            m->wz_set=0.f;
        }
        if (elapsed>5000U || dt>10U) {
            g_stair.fault=dt>10U ? STAIR_TIMING : STAIR_TIMEOUT;
            if (g_stair.local_test) return stop_approach(m,g_stair.fault,now);
            if (CHASSIS_STAIR_DRIVE_ENABLE) {
                m->vx_set=m->wz_set=0.f;
                m->L_set=l->leg_L_set=r->leg_L_set=RL_DEFAULT_HEIGHT_M;
            }
            enter(STAIR_DONE,now);
            return STAIR_PASS;
        }
        int dynamic_hit=impact(m,&imu,now);
        int stall_hit=detect_stall(m,imu.ax,now);
        if (!dynamic_hit && !stall_hit) {
            if (g_stair.local_test && g_stair.moving) {
                if (!g_stair.armed) {
                    g_stair.limit_mask=STAIR_LIM_UNARMED;
                    return stop_approach(m,STAIR_LIMIT,now);
                }
                if (now-st.run_since>350U && fabsf(g_stair.speed_mps)<.10f && !g_stair.stall_candidate) {
                    if (!st.blocked) {st.blocked=1;st.blocked_since=now;}
                    if (now-st.blocked_since>=600U) return stop_approach(m,STAIR_TIMEOUT,now);
                } else st.blocked=0;
            }
            return STAIR_PASS;
        }
        g_stair.hit_kind=dynamic_hit ? STAIR_HIT_KNN : STAIR_HIT_STALL;
        g_stair.contact=1;
        if (!g_stair.drive_enabled)
            return g_stair.local_test?stop_approach(m,STAIR_OK,now):STAIR_PASS;
        /* Do not take over from a controller that has not completed its ramp
         * or from a stale/failed previous CAN output. */
        chassis_output_snapshot_t last;
        if (g_chassis_rl_ctrl.ramp_scale<1.f ||
            chassis_last_sent(&last)!=CHASSIS_OUTPUT_OK ||
            last.owner!=CHASSIS_OWNER_RL || last.source!=chassis_selected_source ||
            (uint32_t)(xTaskGetTickCount()-last.tick)>CHASSIS_OUTPUT_MAX_AGE_TICKS)
            return g_stair.local_test?stop_approach(m,STAIR_FEEDBACK,now):STAIR_PASS;
        g_stair.moving=0;
        /* A confirmed stall starts at rest. Do not integrate residual approach speed. */
        if (!dynamic_hit) st.speed=0.f;
        st.raw_speed=st.speed;
        st.raw_forward=0.f;
        st.motion_speed=0.f;
        st.wheel_cx=0.f;
        st.hip0_x=len*sinf(a);
        st.prev_angle=a;
        st.prev_hip_rel=st.hip0_x;
        st.wheel_c_speed=0.f;
        st.hip_speed=0.f;
        st.wheel_anchored=0U;
        st.wheel_liftoff=0U;
        st.liftoff_ms=0U;
        st.hold_blend=0.f;
        st.position_uncertainty=.020f;
        st.velocity_good_ms=0U;
        st.velocity_latched=0U;
        st.progress_ms=0U;
        st.capture_good_ms=0U;
        st.capture_latched=0U;
        g_stair.capture_drive=0.f;
        /* Snapshot is CAN 1,2,3,4. apply() uses left ahead/back, right ahead/back. */
        st.tau[0]=clip(last.joint[2],MAX_TAU_NM);
        st.tau[1]=clip(last.joint[3],MAX_TAU_NM);
        st.tau[2]=clip(last.joint[1],MAX_TAU_NM);
        st.tau[3]=clip(last.joint[0],MAX_TAU_NM);
        /* Retain differential leg support briefly, not the RL swing torque. */
        for (unsigned j=0;j<2;j++)
            st.preload[j]=0.5f*(st.tau[2*j]-st.tau[2*j+1]);
        st.contact_pitch=p;
        st.contact_start=now;
        st.contact_angle=a;
        st.contact_length=len;
        g_stair.lean_angle=acosf((.01f*g_stair.step_cm+drop(0.f)-RADIUS_M)/len);
        st.edge_offset=clip(fminf(l->leg_L*sinf(al),r->leg_L*sinf(ar)),.020f);
        g_stair.length_ref=len;
        g_stair.angle_ref=a;
        enter(STAIR_CONTACT,now);
        elapsed=dt=0;
        st.output_ms=now;
    }
    m->vx_set=m->wz_set=0.f;
    m->chassis_state=CLIMB_THE_STAIRS;
    m->chassis_climb_stage=st.stage<STAIR_SWING ? FALL_DOWN :
                           st.stage==STAIR_SWING ? LEGS_TURN : LEGS_SHORT;
    if (dt>10U) return fail(STAIR_TIMING);
    uint8_t limits=0;
    if (fabsf(imu.angle_roll)>0.22f) limits|=STAIR_LIM_ROLL;
    if (p< -0.2f) limits|=STAIR_LIM_PITCH_BACK;
    if (p>0.60f) limits|=STAIR_LIM_PITCH_FRONT;
    if (fabsf(al-ar)>0.16f) limits|=STAIR_LIM_ANGLE_DIFF;
    if (fabs(l->leg_L-r->leg_L)>0.025) limits|=STAIR_LIM_LENGTH_DIFF;
    if (l->leg_L<0.15 || l->leg_L>0.332) limits|=STAIR_LIM_LEFT;
    if (r->leg_L<0.15 || r->leg_L>0.332) limits|=STAIR_LIM_RIGHT;
    g_stair.limit_mask=limits;
    /* Limits remain observable in RTT. They no longer stop this mode. */
    /* Independent inertial integral kept solely for cross-checking. */
    float dt_s=dt*0.001f;
    float ax=imu.ax*cosf(p)+imu.az*sinf(p);
    st.raw_forward+=(st.raw_speed+0.5f*ax*dt_s)*dt_s;
    st.raw_speed+=ax*dt_s;
    /* Compute signed joint torque proxies before anchor/liftoff checks. */
    g_stair.stance_nm[0]=m->Joint_Left_Back.chassis_motor_measure->Torque-
                          m->Joint_Left_Ahead.chassis_motor_measure->Torque;
    g_stair.stance_nm[1]=m->Joint_Right_Ahead.chassis_motor_measure->Torque-
                          m->Joint_Right_Back.chassis_motor_measure->Torque;
    g_stair.down_nm[0]=-m->Joint_Left_Ahead.chassis_motor_measure->Torque-
                        m->Joint_Left_Back.chassis_motor_measure->Torque;
    g_stair.down_nm[1]=m->Joint_Right_Ahead.chassis_motor_measure->Torque+
                       m->Joint_Right_Back.chassis_motor_measure->Torque;
    int loaded=g_stair.stance_nm[0]>1.f && g_stair.stance_nm[1]>1.f;
    /* Kinematic hip displacement inside stair module only (do NOT touch
     * global kf_dx, which RL may depend on). Old kf_dx-based controller
     * displacement integration is disabled here. */
    float left=-RADIUS_M*m->Wheel_Left.chassis_motor_measure->speed_rads;
    float right=RADIUS_M*m->Wheel_Right.chassis_motor_measure->speed_rads;
    float wheel=.5f*(right+left);
    float hip_rel=len*sinf(a);
    float da_dt=dt_s>0.f ? (a-st.prev_angle)/dt_s : 0.f;
    float drel_dt=dt_s>0.f ? (hip_rel-st.prev_hip_rel)/dt_s : 0.f;
    st.prev_angle=a;
    st.prev_hip_rel=hip_rel;
    st.wheel_c_speed=wheel+RADIUS_M*da_dt;
    st.hip_speed=st.wheel_c_speed+drel_dt;
    st.wheel_cx+=st.wheel_c_speed*dt_s;
    float kin_forward=st.wheel_cx+(hip_rel-st.hip0_x);
    float cross_err=fabsf(kin_forward-st.raw_forward);
    uint32_t contact_ms=now-st.contact_start;
    /* Wheel liftoff: unloaded (both stance < 1 Nm) or wheel spinning well
     * above inertial body speed for 20 ms continuously. */
    int liftoff_now=contact_ms>=20U &&
        (!loaded || (wheel>st.raw_speed+.30f && wheel>.25f));
    if (liftoff_now) {
        st.liftoff_ms+=dt;
        if (st.liftoff_ms>=20U) st.wheel_liftoff=1U;
    } else {
        st.liftoff_ms=0U;
        if (loaded && wheel<st.raw_speed+.15f) st.wheel_liftoff=0U;
    }
    st.wheel_anchored=(fabsf(st.wheel_c_speed)<.08f) && loaded && !st.wheel_liftoff;
    g_stair.speed_disagreement=cross_err;
    g_stair.wheel_skew=fabsf(left-right);
    int in_swing=(st.stage>=STAIR_SWING);
    if (!isfinite(kin_forward) || !isfinite(st.wheel_c_speed) ||
        !isfinite(left) || !isfinite(right) || !isfinite(st.raw_forward)) {
        st.position_uncertainty=.5f;
        st.velocity_good_ms=0U;
    } else if (in_swing) {
        /* Wheels lift off during SWING; freeze uncertainty growth so airborne
         * wheel speed does not lock out tucking and retraction. */
        st.velocity_good_ms=0U;
    } else if (stair_contact_corroborated(
                   imu_ok && chassis_motors_ready() && isfinite(ax) && isfinite(p),
                   loaded,liftoff_now,st.wheel_liftoff,g_stair.wheel_skew,
                   left,right,cross_err)) {
        int recover=g_stair.wheel_skew<.12f && fabsf(left)<.30f && fabsf(right)<.30f &&
                    cross_err<.03f;
        if (recover) {
            st.velocity_good_ms=(uint32_t)fminf(15.f,(float)(st.velocity_good_ms+dt));
        } else st.velocity_good_ms=0U;
        st.position_uncertainty=stair_contact_uncertainty(st.position_uncertainty,cross_err,
                                                         dt_s,st.velocity_good_ms>=15U);
    } else if (!st.wheel_anchored) {
        st.velocity_good_ms=0U;
        st.position_uncertainty=fminf(.5f,st.position_uncertainty+.25f*dt_s);
    } else if (cross_err<.015f) {
        st.velocity_good_ms=0U;
        /* Decay uncertainty faster when anchored and cross-check agrees. */
        st.position_uncertainty=fmaxf(.015f,st.position_uncertainty-.30f*dt_s);
    } else st.velocity_good_ms=0U;
    uint8_t reason=0;
    if (!isfinite(kin_forward) || !isfinite(left) || !isfinite(right) || !isfinite(st.raw_forward)) reason|=1U;
    /* Skip inertial cross-check when |p| > 0.08 rad to avoid gravity leakage. */
    int check_cross=(!in_swing && fabsf(p)<=.08f);
    if (check_cross && (!isfinite(cross_err) || cross_err>=.060f)) reason|=2U;
    if (!isfinite(g_stair.wheel_skew) || g_stair.wheel_skew>=.20f) reason|=4U;
    if (fabsf(left)>=1.2f || fabsf(right)>=1.2f) reason|=8U;
    if (st.position_uncertainty>.040f) reason|=16U;
    if (!in_swing && st.wheel_liftoff) reason|=32U;
    st.velocity_latched=(reason==0U) ? 1U : 0U;
    g_stair.motion_reason=reason;
    g_stair.motion_valid=st.velocity_latched;
    st.motion_speed=st.hip_speed;
    g_stair.forward_m=kin_forward;
    g_stair.position_uncertainty=st.position_uncertainty;
    st.speed=st.motion_speed;
    g_stair.raw_forward=st.raw_forward;
    g_stair.motion_speed=st.motion_speed;
    /* The rear-most / lowest wheel is the limiting one, not the mean. */
    float hip_x=g_stair.forward_m-RADIUS_M;
    float rear=fmaxf(l->leg_L*sinf(al),r->leg_L*sinf(ar));
    g_stair.wheel_x_m=hip_x-rear;
    /* Approximate the non-base mass at the trailing wheel line. Reserve
     * 80 ms of rollback, with no credit for future forward motion. */
    float guarded_hip=hip_x+fminf(0.f,st.edge_offset)+0.080f*fminf(st.speed,0.f);
    g_stair.com_margin_m=guarded_hip-0.37f*fmaxf(rear,0.f);
    float left_gap=drop(p)-l->leg_L*cosf(al)-RADIUS_M;
    float right_gap=drop(p)-r->leg_L*cosf(ar)-RADIUS_M;
    g_stair.wheel_clearance_m=fminf(left_gap,right_gap);
    g_stair.left_load=effort(&m->Joint_Left_Ahead,&m->Joint_Left_Back);
    g_stair.right_load=effort(&m->Joint_Right_Ahead,&m->Joint_Right_Back);
    g_stair.geometry_residual=g_stair.wheel_clearance_m;
    /* State 0: before face, 1: face/upper uncertainty, 2: clearance.
     * A negative gap near the face is expected while the lower wheel is
     * still on the floor. It must not itself trigger tracking failure. */
    g_stair.geometry_state=(st.position_uncertainty>.04f || fminf(al,ar)<-.08f) ? 3U :
        g_stair.wheel_x_m<=-RADIUS_M+.02f ? 0U :
        g_stair.wheel_clearance_m>=.015f ? 2U : 1U;

    /* Independent inertial and leg geometry checks. Only the contact
     * transfer estimate uses the nominal CAD moving-mass lever (0.25).
     * Retraction retains the conservative 0.37 and rollback allowance. */
    g_stair.hip_x=hip_x+st.edge_offset;
    g_stair.transfer_margin=g_stair.hip_x+.080f*fminf(st.speed,0.f)-.25f*fmaxf(rear,0.f);
    g_stair.ba_gap=RADIUS_M+fminf(l->leg_L*cosf(al),r->leg_L*cosf(ar))-
        g_stair.step_cm*.01f-(.173f-.072f*a);
    /* Removed |wy| < 0.8 and |pitch_pred| < 0.075 restrictions from level. */
    int level=fabsf(p)<.075f;
    /* Safety-inside restriction for tuck/retract disabled per user request. */
    int inside=g_stair.support;
    int position_ok=g_stair.motion_valid && st.position_uncertainty<=.04f &&
                    isfinite(cross_err) && cross_err<.06f &&
                    g_stair.geometry_state!=3U;
    int enough_length=l->leg_L>.285 && r->leg_L>.285;
    int spread=fminf(l->leg_L*sinf(al),r->leg_L*sinf(ar))>.08f;
    /* Deduct the accumulated position uncertainty before transfer. */
    int transfer=loaded && position_ok && g_stair.transfer_margin>st.position_uncertainty &&
        enough_length && st.speed>=-.02f && spread;
    int support_ready=stair_support_ready(transfer,g_stair.transfer_margin,
                                           st.position_uncertainty,g_stair.ba_gap);
    g_stair.transfer_checks=(level?1U:0U)|(loaded?2U:0U)|(position_ok?4U:0U)|
        (g_stair.transfer_margin>st.position_uncertainty?8U:0U)|(enough_length?16U:0U)|
        (st.speed>=-.02f?32U:0U)|(spread?64U:0U)|(transfer?128U:0U);
    g_stair.gate_mask=(level?1U:0U)|(loaded?2U:0U)|(transfer?4U:0U)|
        (g_stair.ba_gap<.035f?8U:0U)|(inside?16U:0U)|
        (g_stair.down_nm[0]>2.f && g_stair.down_nm[1]>2.f?32U:0U);
    g_stair.retract_allowed=0U;
    if (st.stage!=STAIR_SWING) g_stair.swing_tuck_allowed=0U;
    g_stair.push_nm=g_stair.contact_wheel_nm=0.f;
    g_stair.retain[0]=g_stair.retain[1]=0.f;
    g_stair.bias_nm[0]=g_stair.bias_nm[1]=0.f;
    float goal_a=g_stair.lean_angle,goal_l=LONG_M;
    uint32_t duration=STAIR_CONTACT_MS;
    switch (st.stage) {
    case STAIR_CONTACT:
    case STAIR_SUPPORT: {
        if (st.stage==STAIR_SUPPORT) duration=0U;
        uint32_t ms=now-st.contact_start;
        uint8_t capture=0;
        if (p<-.10f || g_stair.pitch_pred<-.16f) capture|=1U;
        /* Only latch nose-up rate capture when actually pitched nose-up;
         * ignore the upward rebound immediately after a nose-down impact. */
        if (p<-.05f && -imu.wy<-.8f) capture|=2U;
        if (a<st.contact_angle-.08f) capture|=4U;
        if (capture) {st.capture_latched=1U;st.capture_good_ms=0U;}
        else if (st.capture_latched) {
            if (p>-.06f && fabsf(imu.wy)<.35f && a>st.contact_angle-.04f)
                st.capture_good_ms+=dt;
            else st.capture_good_ms=0U;
            if (st.capture_good_ms>=80U) st.capture_latched=0U;
        }
        g_stair.capture_reason=capture | (st.capture_latched ? 8U : 0U);
        int hold=st.capture_latched || (!loaded && ms>40U) ||
                 (!g_stair.transferred && a>.48f);
        level_drive(ms,dt,a,p,-imu.wy,hold);
        break;
    }
    case STAIR_SWING: {
        goal_a=BACK_SWING;
        goal_l=SWING_SHORT_M;
        duration=STAIR_SWING_MS;
        float u=ease(elapsed,duration);
        g_stair.swing_tuck_allowed=inside && g_stair.motion_valid &&
            stair_motion_settled(p,imu.wy) &&
            (elapsed>=120U || st.raw_forward>.18f);
        if (g_stair.swing_tuck_allowed && st.swing_tuck_ms<SWING_TUCK_MS) {
            st.swing_tuck_ms+=dt;
            if (st.swing_tuck_ms>SWING_TUCK_MS) st.swing_tuck_ms=SWING_TUCK_MS;
        }
        g_stair.swing_path=u;
        g_stair.swing_tuck=ease(st.swing_tuck_ms,SWING_TUCK_MS);
        g_stair.angle_ref=fmaxf(g_stair.angle_ref,
                               fminf(a+.30f,st.from_a+(goal_a-st.from_a)*u));
        g_stair.length_ref=st.from_l+(goal_l-st.from_l)*g_stair.swing_tuck;
        float keep=1.f-ease(elapsed,180U);
        g_stair.push_nm=g_stair.contact_wheel_nm=STAIR_PUSH_NM*keep;
        g_stair.bias_nm[0]=st.swing_bias[0]*keep;
        g_stair.bias_nm[1]=st.swing_bias[1]*keep;
        g_stair.pitch_used+=clip(p-g_stair.pitch_used,.0015f*dt);
        break;
    }
    case STAIR_RETRACT: {
        goal_a=.5f*(tuck_angle[0]+tuck_angle[1]);
        goal_l=.5f*(tuck_length[0]+tuck_length[1]);
        duration=REAR_LIFT_MS+STAIR_RETRACT_MS;
        float lift=st.from_a+(REAR_LIFT_RAD-st.from_a)*ease(elapsed,REAR_LIFT_MS);
        /* Relaxed rear_ready lower angle bound to 1.50 rad so retract starts promptly. */
        int rear_ready=elapsed>=REAR_LIFT_MS && (st.retract_ms>0U ||
                       (al>1.50f && ar>1.50f && al<REAR_READY_MAX_RAD && ar<REAR_READY_MAX_RAD));
        g_stair.retract_allowed=inside && rear_ready && stair_motion_settled(p,imu.wy);
        if (g_stair.retract_allowed && st.retract_ms<STAIR_RETRACT_MS)
            st.retract_ms+=dt;
        float tuck=ease(st.retract_ms,STAIR_RETRACT_MS);
        st.tuck_asymmetry=tuck;
        g_stair.angle_ref=lift+(goal_a-REAR_LIFT_RAD)*tuck;
        g_stair.length_ref=st.from_l+(goal_l-st.from_l)*tuck;
        break;
    }
    case STAIR_LAND:
        goal_a=g_stair.land_angle;
        goal_l=SHORT_M;
        duration=STAIR_LAND_MS;
        if (stair_landing_advance_allowed(g_stair.wheel_x_m,st.position_uncertainty,
                                          cross_err,left,right,g_stair.motion_valid) &&
            stair_motion_settled(p,imu.wy) && st.land_progress_ms<duration) {
            st.land_progress_ms+=dt;
            if (st.land_progress_ms>duration) st.land_progress_ms=duration;
        }
        float land_progress=ease(st.land_progress_ms,duration);
        g_stair.reference_progress=(float)st.land_progress_ms/(float)duration;
        g_stair.angle_ref=st.from_a+(goal_a-st.from_a)*land_progress;
        st.tuck_asymmetry=1.f-land_progress;
        g_stair.length_ref=st.from_l+(goal_l-st.from_l)*land_progress;
        break;
    default: return fail(STAIR_CANCEL);
    }
    g_stair.world_error=a-g_stair.angle_ref;
    g_stair.relative_error=g_stair.world_error-(p-g_stair.pitch_used);
    g_stair.leg_lead=g_stair.angle_ref-a;
    if (elapsed>duration+(st.stage==STAIR_CONTACT ? 850U : st.stage==STAIR_SWING ? 800U :
                          st.stage==STAIR_LAND ? 1900U : 450U)) return fail(STAIR_TIMEOUT);
    if (fabsf(g_stair.world_error)>.35f || fabsf(len-g_stair.length_ref)>.05f)
        return fail(STAIR_TRACKING);
    float angle_tol=st.stage==STAIR_SWING ? .10f : .07f;
    float length_tol=st.stage==STAIR_SWING ? .015f : .012f;
    int reached=elapsed>=duration && fabsf(al-goal_a)<angle_tol && fabsf(ar-goal_a)<angle_tol &&
                fabs(l->leg_L-goal_l)<length_tol && fabs(r->leg_L-goal_l)<length_tol;
    if (st.stage==STAIR_RETRACT)
        reached=elapsed>=duration && fabsf(al-tuck_angle[0])<angle_tol &&
                fabsf(ar-tuck_angle[1])<angle_tol && fabs(l->leg_L-tuck_length[0])<length_tol &&
                fabs(r->leg_L-tuck_length[1])<length_tol;
    if (st.stage==STAIR_LAND && st.land_progress_ms<duration) reached=0;
    g_stair.swing_checks=(level?1U:0U)|(position_ok?2U:0U)|
        (g_stair.com_margin_m>COM_MARGIN_M?4U:0U)|(g_stair.geometry_state==2U?8U:0U)|
        (guarded_hip-SHORT_M>SHORT_WHEEL_MARGIN_M?16U:0U)|
        (g_stair.forward_m>.24f?32U:0U)|(reached?64U:0U)|
        (st.swing_tuck_ms>=SWING_TUCK_MS?128U:0U);
    /* Apply the nose-down trip during landing. */
    if (st.stage==STAIR_LAND && p>.14f)
        return fail(STAIR_TRACKING);
    switch (st.stage) {
    case STAIR_CONTACT:
        /* Qualify the complete SUPPORT gate here; the next state no longer
         * restarts an equivalent dwell while the transient is passing. */
        if (stable(support_ready,now,10U)) {
            g_stair.transferred=1U;
            enter(STAIR_SUPPORT,now);
        }
        break;
    case STAIR_SUPPORT:
        if (support_ready) {
            g_stair.support=1U;
            st.swing_tuck_ms=0U;
            st.swing_bias[0]=g_stair.bias_nm[0];
            st.swing_bias[1]=g_stair.bias_nm[1];
            enter(STAIR_SWING,now);
        }
        break;
    case STAIR_SWING:
        if (stable(reached && inside && g_stair.motion_valid && stair_motion_settled(p,imu.wy) &&
                   st.swing_tuck_ms>=SWING_TUCK_MS && g_stair.forward_m>.24f,now,80U)) {
            st.retract_ms=0;
            st.tuck_asymmetry=0.f;
            enter(STAIR_RETRACT,now);
        }
        break;
    case STAIR_RETRACT:
        /* wheel_x_m gate removed per user request. */
        if (stable(reached && g_stair.retract_allowed && st.retract_ms>=STAIR_RETRACT_MS,now,80U)) {
            g_stair.retract_allowed=0U;
            st.land_progress_ms=0U;
            enter(STAIR_LAND,now);
        }
        break;
    case STAIR_LAND:
        /* Near horizontal, opposing vertical wheel load acts through
         * the common rotation of both joints. A half-difference alone
         * can indicate a link resting on the edge with no tire contact. */
        /* Both independent displacement estimates must agree before the
         * wheel-position estimate is used. Frozen airborne uncertainty alone
         * is not evidence that position is trustworthy. */
        stair_landing_inputs_t landing={
            .pitch=p,.roll=imu.angle_roll,.pitch_rate=imu.wy,
            .wheel_x=g_stair.wheel_x_m,.uncertainty=st.position_uncertainty,
            .displacement_disagreement=cross_err,
            .left_load=g_stair.down_nm[0],.right_load=g_stair.down_nm[1],
            .left_speed=left,.right_speed=right,.body_speed=st.motion_speed,
            .feedback_ok=imu_ok && chassis_motors_ready() && g_stair.motion_valid
        };
        uint8_t land_checks=stair_landing_checks(&landing);
        if (land_checks&STAIR_LAND_POSITION) g_stair.gate_mask|=64U;
        if (land_checks==STAIR_LAND_ALL) g_stair.gate_mask|=128U;
        g_stair.landed=stable(reached && land_checks==STAIR_LAND_ALL &&
            fabsf(left_gap)<.014f && fabsf(right_gap)<.014f &&
            fabs(l->leg_d_L)<.12 && fabs(r->leg_d_L)<.12,now,150U);
        if (g_stair.landed) {
            enter(STAIR_RECOVER,now);
            chassis_rl_request_righting();
            return STAIR_PASS;
        }
        break;
    default: break;
    }
    g_stair.stable_ms=st.settling ? (uint16_t)fminf(65535.f,(float)(now-st.stable)) : 0U;
    return STAIR_POSITION;
}

/* Outputs are cleared by caller. No partial writes if either side fails. */
void chassis_stair_apply(chassis_move_t *m)
{
    Leg_state_t *legs[2]={&m->Left_Leg,&m->Right_Leg};
    joint_motor_t *motors[4]={&m->Joint_Left_Ahead,&m->Joint_Left_Back,
                              &m->Joint_Right_Ahead,&m->Joint_Right_Back};
    float target[4],next[4],requested[4];
    if (!g_stair.drive_enabled || st.stage<STAIR_CONTACT || st.stage>STAIR_LAND) return;
    for (unsigned i=0;i<2;i++) {
        Leg_state_t *leg=legs[i];
        float sign=i ? 1.f : -1.f;
        float blend=st.stage>=STAIR_RETRACT ? st.tuck_asymmetry : 0.f;
        float angle=g_stair.angle_ref+blend*.5f*(tuck_angle[i]-tuck_angle[1U-i]);
        leg->leg_phi0_set=-HALF_PI_F+sign*(g_stair.pitch_used-angle);
        leg->leg_L_set=g_stair.length_ref+blend*.5f*(tuck_length[i]-tuck_length[1U-i]);
        leg->inverse_status=rm26_leg_inverse(&leg->model,leg->leg_L_set,leg->leg_phi0_set,
            leg->hip_q2,leg->hip_q1,
            target+2*i,target+2*i+1);
        leg->inverse_valid=leg->inverse_status==RM26_LEG_OK;
        if (!leg->inverse_valid) {fail(STAIR_INVERSE);return;}
        leg->hip_q1_set=target[2*i+1];
        leg->hip_q2_set=target[2*i];
    }
    float slew=(st.last-st.output_ms)*MAX_RATE_NM_MS;
    st.output_ms=st.last;
    for (unsigned i=0;i<4;i++) {
        const Joint_Motor_t *fb=motors[i]->chassis_motor_measure;
        float e=remainderf(target[i]-fb->Position,TWO_PI_F);
        if (!isfinite(e) || !isfinite(fb->Speed) || fabsf(e)>0.55f ||
            fabsf(fb->Speed)>25.f || fb->Status!=1U) {fail(STAIR_TRACKING);return;}
        /* Same raw encoder/torque convention as RL (both policy signs cancel). */
        float bias=g_stair.bias_nm[i/2];
        if (i&1U) bias=-bias;
        requested[i]=clip(STAIR_JOINT_KP*e-STAIR_JOINT_KD*fb->Speed+bias,MAX_TAU_NM);
        next[i]=st.tau[i]+clip(requested[i]-st.tau[i],slew);
    }
    if (st.stage==STAIR_CONTACT || st.stage==STAIR_SUPPORT || st.stage==STAIR_SWING) {
        for (unsigned k=0;k<2;k++) {
            unsigned i=2*k;
            float sign=k ? 1.f : -1.f;
            float v=(float)legs[k]->leg_d_L;
            if (!isfinite(v)) v=0.f;
            float want=sign*.5f*(requested[i]-requested[i+1]);
            float lo0=fmaxf(-MAX_TAU_NM,st.tau[i]-slew);
            float hi0=fminf(MAX_TAU_NM,st.tau[i]+slew);
            float lo1=fmaxf(-MAX_TAU_NM,st.tau[i+1]-slew);
            float hi1=fminf(MAX_TAU_NM,st.tau[i+1]+slew);
            float dlo=sign>0 ? .5f*(lo0-hi1) : .5f*(lo1-hi0);
            float dhi=sign>0 ? .5f*(hi0-lo1) : .5f*(hi1-lo0);
            float d=fminf(dhi,fmaxf(dlo,want));
            float common=.5f*(requested[i]+requested[i+1]);
            float cmin=fmaxf(lo0-sign*d,lo1+sign*d);
            float cmax=fminf(hi0-sign*d,hi1+sign*d);
            common=fminf(cmax,fmaxf(cmin,common));
            next[i]=common+sign*d;
            next[i+1]=common-sign*d;
            g_stair.leg_rate[k]=v;
            g_stair.leg_pred[k]=(float)legs[k]->leg_L;
            g_stair.brake[k]=0.f;
            g_stair.support_req[k]=want;
            g_stair.support_out[k]=d;
            g_stair.swing_out[k]=-sign*common;
        }
    }
    for (unsigned i=0;i<4;i++) motors[i]->set_Tp=st.tau[i]=next[i];
    /* Only publish after both inverse solutions and all joint checks pass. */
    if (st.stage<=STAIR_SWING) {
        float nm=g_stair.contact_wheel_nm;
        m->Wheel_Left.Tp=-nm;
        m->Wheel_Right.Tp=nm;
        m->Wheel_Left.set_current=(int16_t)lroundf(-nm*LR_WHEEL_CURRENT_PER_NM);
        m->Wheel_Right.set_current=(int16_t)lroundf(nm*LR_WHEEL_CURRENT_PER_NM);
    }
    chassis_control_set_owner(CHASSIS_OWNER_POSITION);
}
