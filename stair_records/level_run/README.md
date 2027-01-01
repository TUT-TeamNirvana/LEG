# 水平前移方案的无编译复核

[汇总表](summary.csv) 中的 9 组使用 [Python 控制逻辑](../../tests/stair_sim/level_run.py) 和 MuJoCo 4.2。沿用原 LR 机构的网格和总装质量，基于 [实车首帧](../stair_20261230_204141.csv) 设置初始姿态、轮速和关节指令。理想化触发后开始，按每 1 ms 反馈更新，动力学子步 0.25 ms。没有强行推进失败阶段。结果不能替代固件、接近触发、传感器延迟、横滚和 RL 重新平衡验证。

|台高|非轮零件摩擦系数|接触速度 m/s|结果|
|---|---|---|---|
|200 mm|0.30|0.223、0.344、0.400|均后摆超时，髋部相对棱边最大 x 约 168～186 mm|
|200 mm|0.10|0.223|后摆超时|
|200 mm|0.10|0.344、0.400|到达恢复请求，末 40 ms 双轮都在台面有载|
|150 mm|0.30|0.223、0.344、0.400|两次跟踪保护，一次后摆超时|

轮地摩擦系数均为 0.8。对照仅改变非轮零件摩擦，真实摩擦未知。每个同名 CSV 存放逐毫秒状态。stage 表示终止前的控制阶段，fault 非零表示保护。com_cross 是模型质心越棱并稳定 10 ms 的起点，transfer 是控制器确认时间，unloaded 是任一轮地面力低于 1 N 持续 10 ms 的起点。均以接触为时间零点，单位 ms。各组均先越棱和确认，再持续失载，不能排除短时失载或打滑。both_top_40ms 要求到达恢复请求、双轮连续 40 ms 各自台面竖向力超过 1 N、轮心 x 为正、高度误差小于 3 mm。

200 mm、0.344 m/s、摩擦 0.30 时，质心 159 ms 越棱、221 ms 确认、288 ms 出现持续失载，952 ms 后摆超时。非轮件与台面仍发生短时强碰撞。刚性投影凸包的力峰值对接触刚度、初始间隙很敏感，不可当作真实应力。该组未满足前移、重心和缩腿净空的整组要求，不能宣布解决卡阶。摩擦 0.10 时同速案例在 1556 ms 请求恢复，末帧每轮约 27 N。未运行实车 RL 恢复。

在工程根目录复核需要原 CAD 数据和现有 Python 3.12 依赖。脚本使用纯 Python 闭链逆解，不调用 gcc。重新运行会更新本目录 CSV。

```powershell
$env:STAIR_MASS_DIR='D:\bianceng_project\RM_project_H7\middle_chassis\仿真参数'
$env:STAIR_MESH_DIR='D:\bianceng_project\RM_project_H7\middle_chassis\LEG_chassis_LR\tests\stair_sim\mesh_local'
build/stair-review-env/Scripts/python.exe -B tests/stair_sim/level_run.py
```
