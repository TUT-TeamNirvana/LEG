# Model Info — `C2R6_1600`（双向 `±3.5 m/s` 阶跃 + `L=33.08 cm` + 预蹲跳 + `±3°` 零偏综合最终版）

- **Model ID**: `C2R6_1600`
- **Source Checkpoint**: `2026-12-29_15-09-14_ag_c2_zb3deg_v35step_r6_1229/model_1600.pt`
- **Training Lineage**: `C2_800` → `c2r1` (`±3.0°` leg zero-bias DR) → `c2r2` (`SCUT_JUMP_PRE_CROUCH=1` + `airborne_wheel_heading_x_centering=20.0, sigma=0.005`) → `c2r3` (tall leg + all-height spin) → `c2r4` (balance) → `c2r5` (step20 pre-crouch polish) → `c2r6` (`SCUT_DASH_STEP_FIX=1`: `special_mode_min_episode_time=0.0`, `±3.8 m/s`, `lin_vel_xy_soft_sigma=4.0`, `track_lin_vel_xy_soft=4.5`, `model_1600.pt`)
- **Architecture**: `MLP 35 → 256 → 128 → 64 → 6 (ELU)` (pure proprioceptive, no raycast)
- **ONNX Contract**: FP32, opset 17, `observation [N, 35]` → `raw_action [N, 6]`
- **Assist**: `assist.enabled = False` throughout training and evaluation (pure motor)
- **PD Gains (Nominal Sim Reference)**: `KP = 60.0 N·m/rad`, `KD = 2.0 N·m·s/rad`
- **Verification**:
  - `onnx.checker.check_model(..., full_check=True)`: PASS
  - `generate_reference.py --check-onnx`: PASS (`1081` rows, `max_abs_err = 2.861e-06`)
  - `rl_reference_vectors_c2r6_1600.h`: PASS (`6` rows including `dash_vx_n3p5`, `max_abs_err = 4.768e-07`)
  - TorchScript vs PyTorch: `max_diff = 0.000e+00` (`N=1081`)
