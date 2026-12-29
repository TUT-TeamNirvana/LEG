#include "rm26_leg_parameters.h"

/*
 * Source: 仿真参数/右腿_关键运动学参数候选.json, 10mm右侧.
 * Assembly XY axes; fixed reference 髋关节0.2.1短连杆-1.
 * Axis-centre distances rounded from the report to 85/185/103/50/100/225
 * mm; the rigid directed angles are +155 and -155 degrees.
 * This is a geometric mechanism, with no sampled q->position fitting.
 *
 * Right calibration at OW=110 mm: OE raw -4.0438318253, OB raw 1.4051647186.
 * Hold OE offset fixed. OB minus OE (unwrapped) = 3.34099466088 rad.
 * Equivalent CAD reference: OE -3.9938583374, OB 0.5976801734 rad.
 * Length constrains only the difference; absolute pitch is not verified.
 * The confirmed physical positive rotation is counter-clockwise when viewed
 * from the mechanical/CAD side, corresponding to the positive CAD +Z angle.
 * Therefore both encoder-to-CAD-geometry directions are +1.0.  The chain
 * ratio remains 1:1.
 * Model input order is geometric OE/OB, i.e. ahead 0x002/back 0x001 for the
 * confirmed right-leg motor arrangement. Offsets below map the equivalent readings
 * to the CAD reference OE/OB angles;
 * they are geometric zero offsets, not sampled-position fitting parameters.
 * Later tests change these parameters rather than re-fit geometry.
 * Output x = assembly X, output y = assembly Y.  The previous -Y mirror
 * produced the opposite physical wheel-height direction in the position test.
 * torque_command_sign=-1 retains the existing right-leg PID convention,
 * independently of the assumed positive ENCODER angle direction.
 */
const rm26_leg_robot_parameters_t g_rm26_leg_robot_parameters = {
    /* 10mm left CAD: q1=OE/ahead 0x003, q2=OB/back 0x004.
     * Post-remount reference: 120 SWD samples per joint, RTT zero command.
     * Reference offsets and positive encoder directions are configured;
     * validate the geometry and full chassis control on the physical mechanism. */
    .left = {
        .input = {
            { .offset_rad = 0.62047230003f, .direction = 1.0f,
              .transmission_ratio = 1.0f, .torque_command_sign = 1.0f,
              .configured = 1U }, /* OE: raw reference -0.6765470505 */
            { .offset_rad = -5.58160353735f, .direction = 1.0f,
              .transmission_ratio = 1.0f, .torque_command_sign = 1.0f,
              .configured = 1U }, /* OB: raw reference 3.0382623672 */
        },
        .linkage = {
            .hip_to_thigh_pivot_m = 0.085f,
            .hip_to_knee_m = 0.185f,
            .hip_to_small_end_m = 0.085f,
            .long_link_to_coupler_m = 0.103f,
            .coupler_length_m = 0.103f,
            .long_link_to_upper_m = 0.050f,
            .thigh_pivot_to_knee_m = 0.100f,
            .upper_link_length_m = 0.100f,
            .knee_to_upper_m = 0.050f,
            .knee_to_wheel_m = 0.225f,
            .long_link_upper_offset_rad = -2.70526034059f,
            .shank_wheel_offset_rad = 2.70526034059f,
            .cad_to_control_x_sign = 1.0f,
            .cad_to_control_y_sign = 1.0f,
            .closure_branch = 1,
            .upper_branch = 1,
            .configured = 1U,
        },
    },
    .right = {
        .input = {
            {
                .offset_rad = 0.89200589622f, /* OE: thigh, ahead 0x002 */
                .direction = 1.0f,
                .transmission_ratio = 1.0f,
                .torque_command_sign = -1.0f,
                .motor_min_rad = 0.0f,
                .motor_max_rad = 0.0f,
                .limits_enabled = 0U,
                .configured = 1U,
            },
            {
                .offset_rad = -1.21599598678f, /* OB-side input, back 0x001 */
                .direction = 1.0f,
                .transmission_ratio = 1.0f,
                .torque_command_sign = -1.0f,
                .motor_min_rad = 0.0f,
                .motor_max_rad = 0.0f,
                .limits_enabled = 0U,
                .configured = 1U,
            },
        },
        .linkage = {
            .hip_to_thigh_pivot_m = 0.085f,
            .hip_to_knee_m = 0.185f,
            .hip_to_small_end_m = 0.085f,
            .long_link_to_coupler_m = 0.103f,
            .coupler_length_m = 0.103f,
            .long_link_to_upper_m = 0.050f,
            .thigh_pivot_to_knee_m = 0.100f,
            .upper_link_length_m = 0.100f,
            .knee_to_upper_m = 0.050f,
            .knee_to_wheel_m = 0.225f,
            .long_link_upper_offset_rad = 2.70526034059f,
            .shank_wheel_offset_rad = -2.70526034059f,
            .cad_to_control_x_sign = 1.0f,
            .cad_to_control_y_sign = 1.0f,
            .closure_branch = -1,
            .upper_branch = -1,
            .configured = 1U,
        },
    },
};
