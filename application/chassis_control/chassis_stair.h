#ifndef CHASSIS_STAIR_H
#define CHASSIS_STAIR_H

#include "chassis_task.h"

/* CAN remains observation-only. Local commissioning is independently selected. */
#ifndef CHASSIS_STAIR_DRIVE_ENABLE
#define CHASSIS_STAIR_DRIVE_ENABLE 0
#endif
/* DR16, 150 mm. Use the same approach in observation and action trials. */
#define STAIR_LOCAL_VMAX_MPS 0.60f
#define STAIR_LOCAL_HOLD_MS 600U
#define STAIR_LOCAL_RUN_MS 2000U
/* Shared stall thresholds for observation and powered stair attempts. */
#define STAIR_STALL_START_MS 200U
#define STAIR_STALL_HOLD_MS 100U
#define STAIR_STALL_CMD_MPS 0.30f
#define STAIR_STALL_WHEEL_MPS 0.08f
#define STAIR_STALL_BODY_MPS 0.10f
#define STAIR_STALL_TORQUE_NM 0.15f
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
typedef struct {
    stair_stage_t stage;
    stair_fault_t fault;
    uint32_t elapsed_ms;
    uint8_t drive_enabled, armed, contact, support, landed, step_cm;
    uint8_t local_test, moving, detecting;
    uint8_t hit_kind, stall_mask, stall_candidate;
    uint16_t stall_ms, impact_ms;
    float filtered_speed, approach_cmd;
    /* Keep the existing watch expressions alongside the ST02 array layout. */
    union { float wheel_mps[2]; struct { float wheel_left_mps, wheel_right_mps; }; };
    union { float wheel_nm[2]; struct { float wheel_left_nm, wheel_right_nm; }; };
    float confidence, speed_mps, pitch_down, left_angle, right_angle;
    float length_ref, angle_ref, lean_angle, land_angle;
    float forward_m, wheel_x_m, wheel_clearance_m, left_load, right_load;
} stair_diag_t;
extern volatile stair_diag_t g_stair;

typedef enum { STAIR_PASS, STAIR_POSITION, STAIR_INHIBIT } stair_output_t;
/* Chassis task only. Prepare before publishing the observation, apply after clearing outputs. */
stair_output_t chassis_stair_prepare(chassis_move_t *m, const TwoBoardControlGimbal_t *cmd,
                                     uint32_t now_ms);
void chassis_stair_apply(chassis_move_t *m);
void chassis_stair_rtt_init(void);
void chassis_stair_rtt_sample(const chassis_move_t *m);
#endif
