#ifndef CHASSIS_STAIR_H
#define CHASSIS_STAIR_H

#include "chassis_task.h"

/* CAN remains observation-only. Local commissioning is independently selected. */
#ifndef CHASSIS_STAIR_DRIVE_ENABLE
#define CHASSIS_STAIR_DRIVE_ENABLE 0
#endif
/* DR16 uses selector 3 (200 mm) for observation and action trials. */
#define STAIR_LOCAL_VMAX_MPS 0.55f
#define STAIR_LOCAL_HOLD_MS 600U
#define STAIR_LOCAL_RUN_MS 2000U
#define STAIR_KNN_CONF_MAX 0.90f
#define STAIR_KNN_MIN_MPS 0.15f
#define STAIR_KNN_HOLD_MS 3U
#define STAIR_DECEL_MPS2 2.0f
#define STAIR_APPROACH_MIN_MPS 0.25f
#define STAIR_APPROACH_MEMORY_MS 160U
/* Shared stall thresholds for observation and powered stair attempts. */
#define STAIR_STALL_START_MS 200U
#define STAIR_STALL_HOLD_MS 100U
#define STAIR_STALL_CMD_MPS 0.30f
#define STAIR_STALL_WHEEL_MPS 0.08f
#define STAIR_STALL_BODY_MPS 0.10f
#define STAIR_STALL_TORQUE_NM 0.15f
#define STAIR_FAST_BODY_MPS 0.18f
#define STAIR_FAST_HOLD_MS 12U
enum { STAIR_HIT_NONE, STAIR_HIT_KNN, STAIR_HIT_STALL, STAIR_HIT_IMPACT = STAIR_HIT_KNN };

typedef enum {
    STAIR_IDLE, STAIR_APPROACH, STAIR_CONTACT, STAIR_SUPPORT,
    STAIR_SWING, STAIR_RETRACT, STAIR_LAND, STAIR_RECOVER,
    STAIR_DONE, STAIR_FAULT
} stair_stage_t;
typedef enum {
    STAIR_OK, STAIR_CANCEL, STAIR_FEEDBACK, STAIR_LIMIT, STAIR_TRACKING,
    STAIR_TIMEOUT, STAIR_INVERSE, STAIR_TIMING, STAIR_RL_TRIP
} stair_fault_t;
enum {
    STAIR_LIM_ROLL=1, STAIR_LIM_PITCH_BACK=2, STAIR_LIM_PITCH_FRONT=4,
    STAIR_LIM_ANGLE_DIFF=8, STAIR_LIM_LENGTH_DIFF=16,
    STAIR_LIM_LEFT=32, STAIR_LIM_RIGHT=64, STAIR_LIM_UNARMED=128
};
enum { CAPTURE_OFF, CAPTURE_BUFFER, CAPTURE_BRAKE, CAPTURE_LEAN, CAPTURE_SETTLE };
typedef struct {
    stair_stage_t stage;
    stair_fault_t fault;
    uint32_t elapsed_ms;
    uint8_t drive_enabled, armed, contact, support, landed, step_cm;
    uint8_t local_test, moving, detecting;
    uint8_t hit_kind, stall_mask, stall_candidate;
    uint8_t fast_stall_ms;
    uint16_t stall_ms, impact_ms;
    float filtered_speed, approach_cmd;
    /* Keep the existing watch expressions alongside the ST02 array layout. */
    union { float wheel_mps[2]; struct { float wheel_left_mps, wheel_right_mps; }; };
    union { float wheel_nm[2]; struct { float wheel_left_nm, wheel_right_nm; }; };
    float confidence, speed_mps, pitch_down, left_angle, right_angle;
    float length_ref, angle_ref, lean_angle, land_angle;
    float forward_m, wheel_x_m, wheel_clearance_m, left_load, right_load;
    float com_margin_m, contact_wheel_nm;
    float pitch_ref, pitch_rate_ref, pitch_pred, pitch_used;
    float retain[2], bias_nm[2];
    /* Signed joint torque proxies, not direct measurements of wheel forces. */
    float stance_nm[2], down_nm[2], transfer_margin, ba_gap, hip_x;
    float world_error, relative_error, push_nm, leg_lead;
    float leg_rate[2], leg_pred[2], brake[2];
    float support_req[2], support_out[2], swing_out[2];
    float raw_forward, speed_disagreement, motion_speed, geometry_residual;
    float position_uncertainty, wheel_skew, reference_progress, capture_drive;
    float swing_path, swing_tuck, entry_vx;
    uint16_t stable_ms;
    uint8_t entry_flags, transfer_checks, swing_checks, swing_tuck_allowed;
    uint8_t motion_reason, capture_reason;
    uint8_t motion_valid, geometry_state;
    uint8_t hold_ref;
    uint8_t gate_mask, transferred;
    uint8_t capture_phase, limit_mask;
    uint8_t retract_allowed;
} stair_diag_t;
extern volatile stair_diag_t g_stair;

typedef enum { STAIR_PASS, STAIR_POSITION, STAIR_INHIBIT } stair_output_t;
/* Chassis task only. Prepare before publishing the observation, apply after clearing outputs. */
stair_output_t chassis_stair_prepare(chassis_move_t *m, const TwoBoardControlGimbal_t *cmd,
                                     uint32_t now_ms);
void chassis_stair_apply(chassis_move_t *m);
void chassis_stair_rtt_init(void);
void chassis_stair_rtt_sample(const chassis_move_t *m);
void chassis_manual_rtt_sample(const chassis_move_t *m);
#endif
