#include "chassis_rtt.h"
#include "chassis_stair.h"
#include "chassis_rl_controller.h"
#include "chassis_rl_shadow.h"
#include "Small_Stool_test/small_stool.h"
#include "BMI088driver.h"
#include "chassis_motor_output.h"
#include "detect_task.h"
#include "SEGGER_RTT.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

extern bmi088_real_data_t bmi088_real_data;
extern QEKF_INS_t QEKF_INS;

/* Channel 3, little-endian ST09. Single writer in the chassis task, no
 * formatting, no waiting. Sequence includes records skipped by a full ring. */
static uint8_t stair_buffer[32768] __attribute__((section(".rtt"), aligned(32)));
/* Independent continuous manual observation. Single chassis-task writer. */
static uint8_t manual_buffer[16384] __attribute__((section(".rtt"), aligned(32)));
static int stair_ready;
static int manual_ready;
void chassis_stair_rtt_init(void)
{
    stair_ready=SEGGER_RTT_ConfigUpBuffer(3,"STAIR",stair_buffer,sizeof(stair_buffer),
                                            SEGGER_RTT_MODE_NO_BLOCK_SKIP)>=0;
    manual_ready=SEGGER_RTT_ConfigUpBuffer(4,"MANUAL",manual_buffer,sizeof(manual_buffer),
                                             SEGGER_RTT_MODE_NO_BLOCK_SKIP)>=0;
}

/* Samples continue in every chassis mode, including zero-force and stair
 * fault, once the chassis task has completed its motor startup wait. */
void chassis_manual_rtt_sample(const chassis_move_t *m)
{
    static struct {
        char id[4];
        uint32_t seq,ms,drops,state_tick;
        uint8_t mode,state,source,owner,model_mask,online_mask,imu_finite,period_ms;
        uint8_t output_gate,stair_stage,stair_fault,reserved;
        float q[4],dq[4],torque[4],command[4];
        float length[2],local_angle[2],length_rate[2];
        float pitch,roll,wy,wheel[2],ax,az;
    } r={.id={'M','N','0','1'}};
    _Static_assert(sizeof(r)==148,"MN01 decoder layout");
    static uint32_t last;
    uint32_t now=HAL_GetTick();
    if (!manual_ready || now-last<10U) return;
    last=now;
    chassis_state_snapshot_t s;
    chassis_output_snapshot_t o;
    if (!chassis_control_get_state(&s) || !chassis_control_get_output(&o)) return;
    ++r.seq;
    r.ms=now;
    r.state_tick=s.tick;
    r.mode=(uint8_t)s.mode;r.state=(uint8_t)s.state;
    r.source=(uint8_t)o.source;r.owner=(uint8_t)o.owner;
    r.output_gate=(uint8_t)g_chassis_output_status;
    r.stair_stage=(uint8_t)g_stair.stage;r.stair_fault=(uint8_t)g_stair.fault;
    r.model_mask=(s.left_model_valid?1U:0U)|(s.right_model_valid?2U:0U);
    r.online_mask=0;
    const joint_motor_t *joints[4]={&m->Joint_Left_Ahead,&m->Joint_Left_Back,
                                    &m->Joint_Right_Ahead,&m->Joint_Right_Back};
    const uint8_t toes[4]={CHASSIS_MOTOR5_TOE,CHASSIS_MOTOR6_TOE,
                           CHASSIS_MOTOR4_TOE,CHASSIS_MOTOR3_TOE};
    for (unsigned i=0;i<4;i++) {
        r.q[i]=s.q[i];r.dq[i]=s.dq[i];
        r.torque[i]=joints[i]->chassis_motor_measure->Torque;
        if (!toe_is_error(toes[i]) && joints[i]->chassis_motor_measure->Status==1U)
            r.online_mask|=(uint8_t)(1U<<i);
    }
    /* Store commands in the same LA, LB, RA, RB order as feedback. */
    r.command[0]=o.joint[2];r.command[1]=o.joint[3];
    r.command[2]=o.joint[1];r.command[3]=o.joint[0];
    r.length[0]=(float)m->Left_Leg.leg_L;r.length[1]=(float)m->Right_Leg.leg_L;
    r.local_angle[0]=(float)m->Left_Leg.leg_phi0;r.local_angle[1]=(float)m->Right_Leg.leg_phi0;
    r.length_rate[0]=(float)m->Left_Leg.leg_d_L;r.length_rate[1]=(float)m->Right_Leg.leg_d_L;
    r.pitch=-s.imu.angle_pitch;r.roll=s.imu.angle_roll;r.wy=s.imu.wy;
    r.wheel[0]=-s.dq[4]*0.0635f;r.wheel[1]=s.dq[5]*0.0635f;
    r.ax=s.imu.ax;r.az=s.imu.az;
    r.imu_finite=isfinite(r.pitch) && isfinite(r.roll) && isfinite(r.wy) &&
                 isfinite(r.ax) && isfinite(r.az);
    r.period_ms=10U;
    if (SEGGER_RTT_Write(4,&r,sizeof(r))!=sizeof(r)) ++r.drops;
}
void chassis_stair_rtt_sample(const chassis_move_t *m)
{
    static struct {
        char id[4];
        uint32_t seq,ms,drops,elapsed;
        uint8_t stage,fault,flags,source,owner,gate,step_cm,rl_phase;
        int16_t wheel[2];
        float vx,height,confidence,speed,ax,az,pitch,roll,wy,filtered,wheel_dx,wheel_gap;
        float length[2],angle[2],ref_l,ref_a,forward,wheel_x,gap,load[2];
        float q[4],dq[6],joint[4],torque[4];
        float filtered_speed,approach_cmd,wheel_mps[2],wheel_nm[2];
        uint16_t stall_ms,impact_ms;
        uint8_t hit_kind,stall_mask,stall_candidate,fast_stall_ms;
        float com_margin;
        int16_t contact_mNm;
        uint8_t retract_allowed,reserved;
        int16_t pitch_ref_mrad,rate_ref_mrad_s,pred_mrad,used_mrad;
        int16_t retain_permille[2],bias_mNm[2];
        uint8_t capture_phase,limit_mask,period_ms,free_kib;
        int16_t stance_cNm[2],down_cNm[2],transfer_mm,ba_mm,hip_mm;
        int16_t world_mrad,relative_mrad,push_mNm,lead_mrad;
        uint8_t gate_mask,transferred;
        int16_t leg_rate_mm_s[2],leg_pred_mm[2],brake_permille[2];
        int16_t support_req_cNm[2],support_out_cNm[2],swing_out_cNm[2];
        uint8_t hold_ref,reserved2[3];
        int16_t raw_forward_mm,disagreement_mm_s,motion_mm_s,geometry_mm;
        uint8_t motion_valid,geometry_state,reserved3[2];
        int16_t uncertainty_mm,skew_mm_s,progress_permille,drive_permille;
        uint8_t motion_reason,capture_reason,reserved4[2];
        int16_t swing_permille,tuck_permille,stable_ms,entry_vx_mm_s;
        uint8_t entry_flags,transfer_checks,swing_checks,swing_tuck_allowed;
    } r={.id={'S','T','0','9'}};
    _Static_assert(sizeof(r)==344,"ST09 decoder layout");
    static uint32_t last,tail;
    static uint8_t recording,retry_event;
    uint32_t now=HAL_GetTick();
    if (!stair_ready) return;
    if (g_stair.local_test && g_stair.stage!=STAIR_DONE && g_stair.stage!=STAIR_FAULT) {
        recording=1;tail=now;
    }
    if (!recording) return;
    if (now-tail>1500U) {recording=retry_event=0;return;}
    unsigned space=SEGGER_RTT_GetAvailWriteSpace(3);
    int critical=retry_event || r.stage!=g_stair.stage || r.fault!=g_stair.fault ||
                 r.limit_mask!=g_stair.limit_mask || r.transferred!=g_stair.transferred;
    int event=critical || r.stall_candidate!=g_stair.stall_candidate ||
              r.retract_allowed!=g_stair.retract_allowed || ((r.flags>>3)&1U)!=g_stair.detecting ||
              r.capture_phase!=g_stair.capture_phase || ((r.flags>>1)&1U)!=g_stair.armed ||
              ((r.flags>>2)&1U)!=g_stair.moving ||
              r.motion_reason!=g_stair.motion_reason || r.capture_reason!=g_stair.capture_reason ||
              r.geometry_state!=g_stair.geometry_state ||
              r.swing_tuck_allowed!=g_stair.swing_tuck_allowed;
    /* Drain the queue during approach. Favour contact and stage edges when
     * the probe falls behind. Leave eight slots for transitions and trips. */
    unsigned period=(g_stair.stage>=STAIR_CONTACT && g_stair.stage<=STAIR_LAND) ? 2U :
                    g_stair.stage==STAIR_APPROACH && !g_stair.moving ? 10U :
                    now-tail>250U ? 8U : 4U;
    if (space<12288U && period<4U) period=4U;
    if (space<8192U && period<8U) period=8U;
    if (!event && now-last<period) return;
    if (!critical && space<9U*sizeof(r)) {
        if (now-last>=period) { ++r.seq; ++r.drops; last=now; }
        return;
    }
    chassis_state_snapshot_t s;
    chassis_output_snapshot_t o;
    if (!chassis_control_get_state(&s) || !chassis_control_get_output(&o)) return;
    last=now;
    ++r.seq;r.ms=now;r.elapsed=g_stair.elapsed_ms;
    r.stage=g_stair.stage;r.fault=g_stair.fault;
    r.flags=g_stair.drive_enabled | (g_stair.armed<<1) | (g_stair.moving<<2) |
            (g_stair.detecting<<3) | (g_stair.contact<<4) | (g_stair.support<<5) |
            (g_stair.landed<<6) | (g_stair.local_test<<7);
    r.source=o.source;r.owner=o.owner;r.gate=g_chassis_output_status;
    r.step_cm=g_stair.step_cm;r.rl_phase=chassis_rl_controller_phase();
    r.wheel[0]=o.wheel_left;r.wheel[1]=o.wheel_right;
    r.vx=s.vx_command;r.height=s.height_command;r.confidence=g_stair.confidence;
    r.speed=.5f*(s.dq[5]-s.dq[4])*.0635f;r.ax=s.imu.ax;r.az=s.imu.az;
    r.pitch=-s.imu.angle_pitch;r.roll=s.imu.angle_roll;r.wy=s.imu.wy;
    r.filtered=m->Leg_State.kf_dx;r.wheel_dx=m->Leg_State.wheel_dx;
    r.wheel_gap=m->Leg_State.wheel_dx_Gap;
    r.length[0]=m->Left_Leg.leg_L;r.length[1]=m->Right_Leg.leg_L;
    r.angle[0]=g_stair.left_angle;r.angle[1]=g_stair.right_angle;
    r.ref_l=g_stair.length_ref;r.ref_a=g_stair.angle_ref;
    r.forward=g_stair.forward_m;r.wheel_x=g_stair.wheel_x_m;r.gap=g_stair.wheel_clearance_m;
    r.load[0]=g_stair.left_load;r.load[1]=g_stair.right_load;
    memcpy(r.q,s.q,sizeof(r.q));memcpy(r.dq,s.dq,sizeof(r.dq));
    memcpy(r.joint,o.joint,sizeof(r.joint));
    r.torque[0]=m->Joint_Right_Back.chassis_motor_measure->Torque;
    r.torque[1]=m->Joint_Right_Ahead.chassis_motor_measure->Torque;
    r.torque[2]=m->Joint_Left_Ahead.chassis_motor_measure->Torque;
    r.torque[3]=m->Joint_Left_Back.chassis_motor_measure->Torque;
    r.filtered_speed=g_stair.filtered_speed;
    r.approach_cmd=g_stair.approach_cmd;
    /* The trigger snapshot freezes at contact. Continue measuring wheel
     * motion and CAN torque through contact, the fault and rebound. */
    r.wheel_mps[0]=-s.dq[4]*0.0635f;
    r.wheel_mps[1]= s.dq[5]*0.0635f;
    r.wheel_nm[0]=-m->Wheel_Left.chassis_motor_measure->Torque;
    r.wheel_nm[1]= m->Wheel_Right.chassis_motor_measure->Torque;
    r.stall_ms=g_stair.stall_ms;
    r.impact_ms=g_stair.impact_ms;
    r.hit_kind=g_stair.hit_kind;
    r.stall_mask=g_stair.stall_mask;
    r.stall_candidate=g_stair.stall_candidate;
    r.fast_stall_ms=g_stair.fast_stall_ms;
    r.com_margin=g_stair.com_margin_m;
    r.contact_mNm=(int16_t)lroundf(g_stair.contact_wheel_nm*1000.f);
    r.retract_allowed=g_stair.retract_allowed;
    r.pitch_ref_mrad=(int16_t)lroundf(1000.f*g_stair.pitch_ref);
    r.rate_ref_mrad_s=(int16_t)lroundf(1000.f*g_stair.pitch_rate_ref);
    r.pred_mrad=(int16_t)lroundf(1000.f*g_stair.pitch_pred);
    r.used_mrad=(int16_t)lroundf(1000.f*g_stair.pitch_used);
    for (unsigned i=0;i<2;i++) {
        r.retain_permille[i]=(int16_t)lroundf(1000.f*g_stair.retain[i]);
        r.bias_mNm[i]=(int16_t)lroundf(1000.f*g_stair.bias_nm[i]);
        r.stance_cNm[i]=(int16_t)lroundf(100.f*g_stair.stance_nm[i]);
        r.down_cNm[i]=(int16_t)lroundf(100.f*g_stair.down_nm[i]);
        r.leg_rate_mm_s[i]=(int16_t)lroundf(fmaxf(-32767.f,fminf(32767.f,1000.f*g_stair.leg_rate[i])));
        r.leg_pred_mm[i]=(int16_t)lroundf(fmaxf(-32767.f,fminf(32767.f,1000.f*g_stair.leg_pred[i])));
        r.brake_permille[i]=(int16_t)lroundf(1000.f*g_stair.brake[i]);
        r.support_req_cNm[i]=(int16_t)lroundf(100.f*g_stair.support_req[i]);
        r.support_out_cNm[i]=(int16_t)lroundf(100.f*g_stair.support_out[i]);
        r.swing_out_cNm[i]=(int16_t)lroundf(100.f*g_stair.swing_out[i]);
    }
    r.capture_phase=g_stair.capture_phase;
    r.limit_mask=g_stair.limit_mask;
    r.period_ms=(uint8_t)period;
    r.free_kib=(uint8_t)(space/1024U);
    r.transfer_mm=(int16_t)lroundf(1000.f*g_stair.transfer_margin);
    r.ba_mm=(int16_t)lroundf(1000.f*g_stair.ba_gap);
    r.hip_mm=(int16_t)lroundf(1000.f*g_stair.hip_x);
    r.world_mrad=(int16_t)lroundf(1000.f*g_stair.world_error);
    r.relative_mrad=(int16_t)lroundf(1000.f*g_stair.relative_error);
    r.push_mNm=(int16_t)lroundf(1000.f*g_stair.push_nm);
    r.lead_mrad=(int16_t)lroundf(1000.f*g_stair.leg_lead);
    r.gate_mask=g_stair.gate_mask;
    r.transferred=g_stair.transferred;
    r.hold_ref=g_stair.hold_ref;
    r.raw_forward_mm=(int16_t)lroundf(fmaxf(-32767.f,fminf(32767.f,1000.f*g_stair.raw_forward)));
    r.disagreement_mm_s=(int16_t)lroundf(fmaxf(0.f,fminf(32767.f,1000.f*g_stair.speed_disagreement)));
    r.motion_mm_s=(int16_t)lroundf(fmaxf(-32767.f,fminf(32767.f,1000.f*g_stair.motion_speed)));
    r.geometry_mm=(int16_t)lroundf(fmaxf(-32767.f,fminf(32767.f,1000.f*g_stair.geometry_residual)));
    r.motion_valid=g_stair.motion_valid;
    r.geometry_state=g_stair.geometry_state;
    r.uncertainty_mm=(int16_t)lroundf(1000.f*g_stair.position_uncertainty);
    r.skew_mm_s=(int16_t)lroundf(fmaxf(0.f,fminf(32767.f,1000.f*g_stair.wheel_skew)));
    r.progress_permille=(int16_t)lroundf(1000.f*g_stair.reference_progress);
    r.drive_permille=(int16_t)lroundf(1000.f*g_stair.capture_drive);
    r.motion_reason=g_stair.motion_reason;
    r.capture_reason=g_stair.capture_reason;
    r.swing_permille=(int16_t)lroundf(1000.f*g_stair.swing_path);
    r.tuck_permille=(int16_t)lroundf(1000.f*g_stair.swing_tuck);
    r.stable_ms=(int16_t)(g_stair.stable_ms>32767U ? 32767U : g_stair.stable_ms);
    r.entry_vx_mm_s=(int16_t)lroundf(fmaxf(-32767.f,fminf(32767.f,1000.f*g_stair.entry_vx)));
    r.entry_flags=g_stair.entry_flags;
    r.transfer_checks=g_stair.transfer_checks;
    r.swing_checks=g_stair.swing_checks;
    r.swing_tuck_allowed=g_stair.swing_tuck_allowed;
    retry_event=0;
    if (SEGGER_RTT_Write(3,&r,sizeof(r))!=sizeof(r)) {
        ++r.drops;
        retry_event=critical;
    }
}

/* Channel 2, non-blocking. Channel 0 is for chassis text and 1 for SystemView.
 * The lower priority test task copies one complete INS iteration with no
 * formatting, SPI access or filter changes in the high priority IMU task. */
static void imu_rtt_poll(void)
{
    static uint8_t buffer[8192] __attribute__((section(".rtt"), aligned(32)));
    static uint8_t ready;
    static uint32_t previous;
    struct {
        char id[4];
        uint32_t ms, updates, stable, converged;
        /* IMU2: raw gyro/accel in S, q/bias/corrected in body FLU. */
        float temperature, gyro[3], accel[3], q[4], bias[3], corrected[3];
        INS_data_t chassis;
    } sample = {.id = {'I','M','U','2'}};
    _Static_assert(sizeof(sample) == 124, "Keep read_rtt.py IMU format in sync");
    if (!ready) {
        if (SEGGER_RTT_ConfigUpBuffer(2, "IMU2", buffer, sizeof(buffer),
                                      SEGGER_RTT_MODE_NO_BLOCK_SKIP) < 0) return;
        ready = 1;
    }
    if (HAL_GetTick() - previous < 20U) return;
    taskENTER_CRITICAL();
    sample.ms = HAL_GetTick();
    sample.updates = (uint32_t)QEKF_INS.UpdateCount;
    sample.stable = QEKF_INS.StableFlag;
    sample.converged = QEKF_INS.ConvergeFlag;
    sample.temperature = bmi088_real_data.temp;
    memcpy(sample.gyro, bmi088_real_data.gyro, sizeof(sample.gyro));
    memcpy(sample.accel, bmi088_real_data.accel, sizeof(sample.accel));
    memcpy(sample.q, QEKF_INS.q, sizeof(sample.q));
    memcpy(sample.bias, QEKF_INS.GyroBias, sizeof(sample.bias));
    memcpy(sample.corrected, QEKF_INS.Gyro, sizeof(sample.corrected));
    sample.chassis = INS_data;
    taskEXIT_CRITICAL();
    previous = sample.ms;
    SEGGER_RTT_Write(2, &sample, sizeof(sample));
}

/* Keep short strokes and support visible independently of the slow LR log.
 * Only copy under the lock. The test task formats and writes non-blocking. */
static void righting_rtt_poll(uint32_t ms)
{
    static const char *const stages[] = {"IDLE", "SIDE", "FLIP", "TUCK", "STAB", "SUPPORT"};
    static uint32_t last, drops;
    static uint8_t active, stage, assist, pushing, sweeping, blending;
    static char line[448];
    if (chassis_rl_controller_phase() != RL_PHASE_RIGHTING) {
        active = 0;
        return;
    }
    chassis_righting_diag_t rd;
    chassis_state_snapshot_t s;
    float cmd[4], fb[4];
    taskENTER_CRITICAL();
    chassis_rl_get_righting_diag(&rd);
    uint8_t push = rd.assist_push != 0.f;
    if (active && ms - last < 20U && stage == rd.stage && assist == rd.assist_active &&
        pushing == push && sweeping == rd.sweeping && blending == rd.blending) {
        taskEXIT_CRITICAL();
        return;
    }
    if (chassis_rl_controller_phase() != RL_PHASE_RIGHTING || !chassis_control_get_state(&s) ||
        s.mode != CHASSIS_RL_CONTROL || xTaskGetTickCount() - s.tick > CHASSIS_OUTPUT_MAX_AGE_TICKS) {
        taskEXIT_CRITICAL();
        return;
    }
    fb[0] = get_joint_left_back_measure_point()->Torque;
    fb[1] = get_joint_left_ahead_measure_point()->Torque;
    fb[2] = get_joint_right_back_measure_point()->Torque;
    fb[3] = get_joint_right_ahead_measure_point()->Torque;
    for (unsigned i = 0; i < 4; ++i) cmd[i] = g_chassis_rl_ctrl.joint_cmd[i];
    taskEXIT_CRITICAL();
    active = 1;
    last = ms;
    stage = rd.stage;
    assist = rd.assist_active;
    pushing = push;
    sweeping = rd.sweeping;
    blending = rd.blending;
    const char *stg = stage < sizeof(stages)/sizeof(stages[0]) ? stages[stage] : "UNK";
    for (unsigned i = 0; i < 4; ++i) {
        cmd[i] *= g_rl_joint_torque_sign[i];
        fb[i] *= g_rl_joint_torque_sign[i];
    }
    int n = snprintf(line, sizeof(line),
        "RG t=%lu stg=%s bl=%u stb=%lu stl=%lu trv=%ld g=%ld,%ld,%ld w=%ld,%ld "
        "quiet=%lu retries=%u assist=%u mixPermil=%ld rb_mNm=%ld "
        "dir=%d sweep=%u pf_mrad=%ld push_mNm=%ld q_mrad=%ld,%ld ref_mrad=%ld,%ld "
        "goal_mrad=%ld,%ld cmd_mNm=%ld,%ld,%ld,%ld fb_mNm=%ld,%ld,%ld,%ld drops=%lu\n",
        (unsigned long)ms, stg, blending, (unsigned long)rd.stable_ms, (unsigned long)rd.stalled_ms,
        lroundf(rd.max_travel * 1000.f),
        lroundf(s.gravity[0]*1000.f), lroundf(s.gravity[1]*1000.f), lroundf(s.gravity[2]*1000.f),
        lroundf(-s.imu.wx*1000.f), lroundf(-s.imu.wy*1000.f),
        (unsigned long)rd.tuck_quiet_ms, rd.assist_count, assist,
        lroundf(rd.wheel_mix*1000.f), lroundf(rd.rollback_nm*1000.f),
        (int)rd.assist_dir, sweeping, lroundf(rd.pitch_filt*1000.f), lroundf(rd.assist_push*1000.f),
        lroundf(rd.measured_center[0]*1000.f), lroundf(rd.measured_center[1]*1000.f),
        lroundf(rd.ref_center[0]*1000.f), lroundf(rd.ref_center[1]*1000.f),
        lroundf(rd.assist_center[0]*1000.f), lroundf(rd.assist_center[1]*1000.f),
        lroundf(cmd[0]*1000.f), lroundf(cmd[1]*1000.f), lroundf(cmd[2]*1000.f), lroundf(cmd[3]*1000.f),
        lroundf(fb[0]*1000.f), lroundf(fb[1]*1000.f), lroundf(fb[2]*1000.f), lroundf(fb[3]*1000.f),
        (unsigned long)drops);
    if (n <= 0 || n >= (int)sizeof(line) || SEGGER_RTT_Write(0, line, (unsigned)n) != (unsigned)n)
        ++drops;
}

static void format_foot(char buf[32], int valid, const float *xy)
{
    if (valid && isfinite(xy[0]) && isfinite(xy[1]))
        snprintf(buf, 32, "%ld,%ld", lroundf(xy[0]*1000), lroundf(xy[1]*1000));
    else
        snprintf(buf, 32, "NA");
}

/* Poll even while the chassis task waits for its first joint feedback.
 * Switches are the last valid frame. Only the live selector grants authority. */
void chassis_rtt_poll(void)
{
    imu_rtt_poll();
    static const char *const src[] = {"OFF", "LOCAL", "BAL200", "CAN", "HEIGHT", "RL_SPIN"};
    static const char *const modes[] = {"ZERO", "FOLLOW", "TOP", "RESCUE", "VMC", "BAL200", "HEIGHT", "RL"};
    static const char *const phases[] = {"WAIT", "LOAD", "RUN", "TRIP"};
    static const char *const rl_phases[] = {"WAIT", "RECV", "RUN", "TRIP", "RIGHT"};
    static const char *const gates[] = {"OK", "WAIT", "STALE", "OFFLINE", "DISABLED", "INVALID"};
    static chassis_input_status_t prev;
    static uint32_t printed, drops, loss_age;
    static char line[384];
    chassis_input_status_t rc;
    chassis_input_status(&rc);
    righting_rtt_poll(rc.ms);
    if (prev.online && !rc.online) {
        ++drops;
        loss_age = rc.age_ms;
    }
    int change = rc.online != prev.online || rc.source != prev.source ||
                 rc.left != prev.left || rc.right != prev.right || rc.can_online != prev.can_online;
    prev = rc;
    if (!change && rc.ms - printed < ((rc.source == CHASSIS_INPUT_HEIGHT || rc.source == CHASSIS_INPUT_HOLD) ? 80U : 200U)) return;
    printed = rc.ms;

    chassis_state_snapshot_t s;
    chassis_output_snapshot_t sent;
    int have_state = chassis_control_get_state(&s);
    chassis_output_status_t gate = chassis_last_sent(&sent);
    uint32_t now = xTaskGetTickCount();
    int fresh = have_state && now - s.tick <= CHASSIS_OUTPUT_MAX_AGE_TICKS;
    unsigned motors = 0;
    for (unsigned i=0; i<6; ++i)
        if (!toe_is_error(CHASSIS_MOTOR1_TOE+i)) motors |= 1U << i;
    char l[32], r[32];
    format_foot(l, fresh && s.left_model_valid && (motors & 0x30) == 0x30, s.foot_xy);
    format_foot(r, fresh && s.right_model_valid && (motors & 0x0c) == 0x0c, s.foot_xy+2);
    const char *mode = !have_state ? "WAIT" : (!fresh ? "STALE" : modes[s.mode]);
    /* Available before the first chassis snapshot, for hand-turn checks in OFF. */
    taskENTER_CRITICAL();
    const motor_measure_t *wl = get_wheel_left_measure_point();
    const motor_measure_t *wr = get_wheel_right_measure_point();
    int rpm_l = wl->speed_rpm, rpm_r = wr->speed_rpm;
    float v_l = -wl->speed_rads * WheelRadius, v_r = wr->speed_rads * WheelRadius;
    taskEXIT_CRITICAL();
    int balancing = now - sent.tick <= CHASSIS_OUTPUT_MAX_AGE_TICKS &&
                    gate == CHASSIS_OUTPUT_OK &&
                    (sent.owner == CHASSIS_OWNER_BALANCE || sent.owner == CHASSIS_OWNER_RL);
    const char *phase_str = "-";
    const rl_phase_t rl_phase = chassis_rl_controller_phase();
    int rl_running = 0;
    if (rc.source == CHASSIS_INPUT_HOLD)
        phase_str = phases[small_stool_phase()];
    else if (fresh && s.mode == CHASSIS_RL_CONTROL) {
        uint8_t jstage = chassis_rl_shadow_is_jumping();
        phase_str = (jstage == 1U) ? "SQUAT" :
                    (jstage == 2U) ? "JUMP"  : rl_phases[rl_phase];
        rl_running = rl_phase == RL_PHASE_ACTIVE && jstage == 0U;
    }
    int n = snprintf(line, sizeof(line),
        "LR t=%lu n=%lu age=%lu rc=%u L=%u R=%u can=%u src=%s mode=%s motors=%02x "
        "CH1=%d Hset_mm=%ld Lmm=%s Rmm=%s gate=%s W=%d,%d JmNm=%ld,%ld,%ld,%ld drops=%lu lastAge=%lu "
        "phase=%s rlFault=%lu bal=%d rpm=%d,%d vmmps=%ld,%ld yawCmd_mrad_s=%ld yaw_mrad_s=%ld\n",
        (unsigned long)rc.ms, (unsigned long)rc.frames, (unsigned long)rc.age_ms,
        rc.online, rc.left, rc.right, rc.can_online, src[rc.source], mode, motors,
        rc.right_y, (rc.source == CHASSIS_INPUT_HEIGHT || rc.source == CHASSIS_INPUT_HOLD)
            ? lroundf(rc.height_m * 1000)
            : (fresh && s.mode == CHASSIS_RL_CONTROL ? lroundf(s.height_command * 1000) : -1L), l, r,
        now - sent.tick > CHASSIS_OUTPUT_MAX_AGE_TICKS ? "NO_TX" : gates[gate],
        sent.wheel_left, sent.wheel_right, lroundf(sent.joint[0]*1000),
        lroundf(sent.joint[1]*1000), lroundf(sent.joint[2]*1000), lroundf(sent.joint[3]*1000),
        (unsigned long)drops, (unsigned long)loss_age,
        phase_str, (unsigned long)g_chassis_rl_ctrl.fault_code, balancing, rpm_l, rpm_r,
        lroundf(v_l * 1000), lroundf(v_r * 1000),
        fresh ? lroundf(s.wz_command * 1000) : 0L, fresh ? lroundf(-s.imu.wz * 1000) : 0L);
    if (n > 0 && n < (int)sizeof(line)) SEGGER_RTT_Write(0, line, (unsigned)n);
    if (g_stair.local_test) {
        n=snprintf(line,sizeof(line),"STAIR150 t=%lu drive=%u stage=%u fault=%u ready=%u moving=%u hit=%u kind=%u mask=%02x stall_ms=%u fast_ms=%u step_cm=%u\n",
            (unsigned long)rc.ms,g_stair.drive_enabled,g_stair.stage,g_stair.fault,
            g_stair.armed,g_stair.moving,g_stair.contact,g_stair.hit_kind,
            g_stair.stall_mask,g_stair.stall_ms,g_stair.fast_stall_ms,g_stair.step_cm);
        if (n>0 && n<(int)sizeof(line)) SEGGER_RTT_Write(0,line,(unsigned)n);
    }
    if (rl_running) {
        /* Undo LR sign reversal to match the policy's right-handed FLU axes. */
        const float mdeg_per_rad = 57295.7795f;
        taskENTER_CRITICAL();
        float policy_vx = g_chassis_rl_shadow.observation[0];
        float trim = g_chassis_rl_shadow.vx_trim;
        uint32_t boost_ticks = g_chassis_rl_ctrl.boost_ticks;
        float last_boost = g_chassis_rl_ctrl.last_boost_nm;
        taskEXIT_CRITICAL();
        n = snprintf(line, sizeof(line),
            "RUN t=%lu pitch_mdeg=%ld roll_mdeg=%ld wx_mrad_s=%ld wy_mrad_s=%ld wz_mrad_s=%ld "
            "vxCmd_mm_s=%ld trim_mm_s=%ld policyVx_mm_s=%ld boostTicks=%lu lastBoost_mNm=%ld\n",
            (unsigned long)rc.ms, lroundf(-s.imu.angle_pitch * mdeg_per_rad),
            lroundf(-s.imu.angle_roll * mdeg_per_rad),
            lroundf(-s.imu.wx * 1000.f), lroundf(-s.imu.wy * 1000.f),
            lroundf(-s.imu.wz * 1000.f), lroundf((policy_vx-trim) * 1000.f),
            lroundf(trim * 1000.f), lroundf(policy_vx * 1000.f),
            (unsigned long)boost_ticks, lroundf(last_boost * 1000.f));
        if (n > 0 && n < (int)sizeof(line)) SEGGER_RTT_Write(0, line, (unsigned)n);
    }
    if (!QEKF_INS.UpdateCount || rc.ms < 3000U) {
        n = snprintf(line, sizeof(line),
            "IMU t=%lu attempts=%lu IDs=%02x,%02x errors=%02x,%02x spi_errors=%lu\n",
            (unsigned long)rc.ms, (unsigned long)bmi088_diag.attempts,
            bmi088_diag.accel_id, bmi088_diag.gyro_id,
            bmi088_diag.accel_error, bmi088_diag.gyro_error, (unsigned long)bmi088_diag.spi_errors);
        if (n > 0 && n < (int)sizeof(line)) SEGGER_RTT_Write(0, line, (unsigned)n);
    }
}
