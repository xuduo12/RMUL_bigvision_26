# test6 视频算法仿真 + 算法改动记录（2026-12-28）

## 1. 算法改动（sp25_port，带开关）

改动文件：`sp25_port/target.py`（新增类属性开关）、`sp25_port/tuned.py`（tuned profile 打开）。
改动前备份：`backup/pre_algo_adaptv2_20261228/`。

新增开关（Target 类属性，tuned/standard profile 均可覆盖）：

| 参数 | 默认(tuned) | 说明 |
|---|---|---|
| `ADAPTIVE_V2_ENABLE` | True（standard=False） | 重捕初期自适应 V2 总开关 |
| `ADAPTIVE_V2_BOOST` | 3000.0 | 重捕初期（update_count < N）临时 V2 |
| `ADAPTIVE_V2_UPDATES` | 12 | 提升持续的有效观测帧数 |

原因：spin_start 0–0.3s 目标启动旋转时 tracker 频繁因 diverged/NIS 丢锁重建，
新建 Target 的 w=0、V2=150 使角速度收敛慢 → 预测滞后。提升重捕前 12 帧的 w 过程噪声，
让 w 快速收敛到真实转速；之后回落到 tuned 的 V2=150 保持稳态精度。

### 回放验证（pixel 真值，中位/p90，deg）

| 指标 | 064400 改前 | 064400 改后 | 064452 改前 | 064452 改后 |
|---|---|---|---|---|
| all | 0.55 / 1.70 | 0.55 / 1.70 | 0.83 / 2.56 | **0.81 / 2.52** |
| spin_start 0-0.3 | 1.89 / 4.08 | 1.88 / 4.01 | **2.63 / 3.58** | **1.03 / 1.63** |
| spin_start 0.3-0.8 | 1.87 / 3.57 | 1.87 / 3.57 | 1.47 / 3.26 | 1.76 / 3.05 |
| spin 3+ | 0.52 / 1.50 | 0.52 / 1.50 | 0.80 / 2.51 | 0.80 / 2.51 |

- `test_golden`：ALL OK（golden planner 6 步 max_err=0，vs sp25_target_ref max|Δx|=0）。
- 064400 基本不变（该 trace 没有 064452 那么明显的重建滞后），064452 主要弱项修复。
- 064452 的 0.3–0.8s 段中位略有回退（1.47→1.76），是 V2 boost 延长到 12 帧的副作用；
  扫描 8/12/16 帧差别很小（见 `exp/exp7_scan.py`）。如需回退：`Target.ADAPTIVE_V2_ENABLE=False`。

## 2. test6 视频测试

视频：`F:/astra/code/6/autoaim_sp25/test6/test6.mp4`（1280×720，30fps，500 帧，走廊拍摄蓝色 4 号平衡机器人）。
权重：`F:/astra/code/6/bruce_autoaim/weights/rm4pt_best.onnx`（从 Bruce 拉取，35,656,858 B，与远端一致）。
流程：`test6/run_test6_detect.py`（rm4pt CPU 检测，31s/500 帧，置信度 0.25）→
`test6/run_test6_algo.py`（PnP + Tracker + Pipeline(njust, tuned) + 误差评估）。

相机假设（视频无标定）：fx=fy=1301.3619，cx=640，cy=360，畸变 0，装甲板 0.1338×0.0521 m，
云台角取 0（固定机位，故相当于方位角跟踪）。真值：bbox 中心像素方位；
按命令的 impact 时刻（t+horizon）插值真值比较，与 trace 评估口径一致。

结果（tuned，含自适应 V2 开/关）：

| | n | med | p75 | p90 | <2° | <1.2° |
|---|---|---|---|---|---|---|
| OFF | 491 | 1.298 | 2.358 | 3.587 | 69% | 46% |
| ON | 491 | 1.295 | 2.353 | 3.588 | 69% | 46% |

- 检测：500/500 帧全部检出（blue four 852 个检测，blue three 30 个误检被颜色/类型过滤/排序屏蔽）。
- 跟踪状态：tracking 496 帧 / detecting 4 帧。
- 自适应 V2 对 test6 基本无影响（目标转速低、几乎不丢锁重建），符合预期；
  该视频验证了检测→PnP→跟踪→选板→弹道→预瞄全链路在真实视频上工作，
  误差中位 1.3°（与 1280×720 假设内参与无真实云台底座有关，只能做相对/功能验证）。

## 3. 复现命令

```
cd F:/astra/code/6/autoaim_sp25
python -m sp25_port.test_golden
python -m sp25_port.replay
python exp/exp7_scan.py
python test6/run_test6_detect.py 0.25
python test6/run_test6_algo.py
```

---

## 4. 2026-12-29 追加：预测框"甩一下"根因排查 + pipeline 两处南理对齐修复

备份：`backup/pre_render_firecolor_20261229/`、`backup/pre_cap_none_fix_20261229/`。

### 预测框甩动的三类来源（逐帧插桩确认）
1. **tuned 参数在 test6 上过拟合/失配导致模型车心漂移**（最主要、最异常的一部分）：
   `tuned` 把 `R_YAW` 放大到 7e-2（原版 4e-3）、加 `R_YAW_SLOW` 调度、`R_ARMOR_BASE` 放大到 0.5（原版 9e-2）。
   结果法向 yaw 与方位观测被弱化后，轨道半径 r 塌缩到 0.111m（`l` 涨到 +0.25m，奇偶板半径 0.11 vs 0.34m 变成椭圆），
   EKF 车心方位偏离真实板群最大达 111px 以上：例如 k=299 唯一检测板在 u=1005，模型车心 u=1138，选板 attack 画在 u=1222（车外空地）；
   k=181 检测在 u=241~383，attack 画在 u=134（左侧空地）。
   换同济原版 `standard` 后：`r` 稳定在 0.163~0.232，test6 开火帧误差中位/p90 从 **1.34°/3.58° → 0.75°/2.02°**，
   最大单帧跳变 **212px → 148px**，pre_aim 帧 **36 → 17**（红框 483 / 绿框 17）。
   注：`tuned` 在 trace 064400/064452 上中位更好（0.55/1.70、0.81/2.52 vs standard 1.81/2.85、1.41/2.91），
   但 trace 上 `tuned` 有 **33%（742/2251）帧处于 pre_aim 禁发**（standard 只有 5%），两者不能混为一个最优配置。
2. **南理 pre_aim 边界预瞄的固有锯齿行为**（原版 `fire_control.cpp` 设计如此）：
   旧板 `|delta| > exit_window(1.2*half≈44°)` 就放弃锁板（`last_idx=-1`）并指向来板侧窗口边界（`boundary_point`，偏移 `±half≈37°`），
   是车体本体角上的虚拟点而非真实板。当 `half<45°` 时 `enter(0.8h)+exit(1.2h)<90°`，四板间隔 90°，
   每次换板在数学上必经过 pre_aim 空档；投影到固定机位画面就表现为跨车心的大幅跳动。
3. **画法本身的跳变**：预测框横向中心用 `t+0.25s`（age 0.073s + 弹飞 ~0.18s）的 `az_attack`（小陀螺下提前量约 35° 本体角），
   宽高和纵向却借用当帧最近的检测框（侧板细框 12~30px 与正板宽框 50~77px 交替，全片切换 62 次），加剧视觉闪烁。
   另外南理原版 `should_shoot` 在普通选板帧还要过 `ShootEvaluator.evaluate(cmd, state.yaw, state.pitch)`（当前实际云台角），
   我们视频里的 `fire_ok` 在 armor 帧恒为 True（只排除了 pre_aim/degraded 不过射线），所以红框精确含义是"处于选板态、非预瞄禁发"。

### 修复 `sp25_port/pipeline.py` 两处与南理原版不一致（均带类属性开关）
- `CAP_ACC_NJUST=True`：`_update_cap` 的 `max_acc` 原来写成 `abs(radians(w)/0.02)`（速度直接除以固定 0.02s），
  南理 `component.cpp:252` 是 `abs((velocity - last_velocity)/dt)`（速度增量除以真实 dt）；同时支持传入陀螺角速度 `gy_rate_rad_s`。
- `NONE_RETURNS_NO_CONTROL=True`：`use_pre_aim=False` 且无板在窗内（`mode="none"`）时，南理 `aim_selected==-1` 返回 `nullopt`（不下发指令）；
  旧代码错误落到 `attack=center`（轨道中心）且 `fire_ok=True`。现改为 `control=False, fire_ok=False, attack=None`。
验证：`test_golden` ALL OK；固定 1 rad/s 恒速测试 `max_acc` 保持 100，二次曲线测试 `max_acc` 收敛到理论值。

### 对比视频
- `test6/test6_annotated_h264.mp4`：原 tuned 参数，H.264（红 464 / 绿 36）
- `test6/test6_annotated_std_h264.mp4`：**同济原版 standard 参数**，H.264（红 483 / 绿 17），车外幻影框已消失，逐帧颜色校验 500/500
- 复现：`python test6/render_test6_video.py standard test6_annotated_std.mp4`（脚本自动生成同名 `_h264.mp4`）

---

## 5. 2026-12-29 深夜复核（对用户指出的 2/3/4/6/10/11/12/15s 逐段抽帧复检后的更正）

> 第 4 节里把 `standard` 版说成"车外幻影框已消失"是不准确的。经用户逐秒指出问题后复检全量 2D/3D 记录并看原视频画面，更正如下。

### A. 属于绘图层错误的（已修，复检通过）
旧 `render_test6_video.py` 预测框横向用 `az_attack`，但纵向 `pv` 与宽高 `bw,bh` 取自"离预测方位最近的当帧检测框"。两者经常不是同一块板：
- **6s 跳到车顶（t=5.80–5.83，k=174–175）**：当帧混入 `num="three"`、尺寸 `13×9 px` 的云台假框（y=278），被借作 `pv`；模型自身投影板 y（`pv_model`）在 404→412 平滑变化，画面上的框却从 y=283 瞬跳回 y=390（单帧纵向跳 106px）。
- **2s 在板左上角（t=2.17，k=65）**：横向最近变成 16px 宽的边缘侧板，借来 `bw` 59→16px、`pv` 347→317（模型 `pv_model` 仅动 4px），画到主板左上。
- 同类纵向跳在 10–12s（k=328→329 单框消失时 `bw` 23→59、`pv` 320→351）也发生。
修复：预测框十字与四边统一由模型同一个 `attack` 3D 点及该槽板朝向投影；高 <15px 假框不喂给 Tracker/EKF（紫框仍画原始检测）。
修复后全片纵向单帧步长：中位 **1.6px**、p90 **7.1px**、最大 **31.7px**（原最大 107px），框宽稳定在 34~84px。

### B. 算法/观测层仍然存在的真实跳变（未掩盖，新固定机位视频中仍可测到）
软限/过滤后 `standard` 固定机位下 `armor→armor` 仍有横向跳变：4.13→4.17s 88px、10.13s 101px、11.00s 116px、12.20s 121px。根因插桩结果：
- **位置方位新息 `innAz` 一直很准**（多在 ±0.5° 内），问题几乎全部出在**法向角观测 `ypr[0]`（`NormalYawOpt`）的镜像分支跳变**：平面薄板四角重投影对法向有镜像双极小值（误差仅差 0.2~1px），全局 argmin 会把 `ypr[0]` 从 `+15.4°` 跳到 `-30.6°`（k=330，而 PnP 的 `eulers` 法向为 `+17.3°→+15.4°` 平滑）。侧面薄板 PnP 法向本身也有 ±80° 翻转到 ∓70°（k=64→65）。
- `ekf.py` 更新逻辑是先更新后算 NIS 计数，**从不拦截异常量测**；40° 假法向新息通过 `P[6,7]` 把 `w` 一帧拉走 1.2 rad/s：
  - k=125：`innNrm=+40.4°` → `dA=+11.9°, dW=+1.26`，`w` 由 -0.62 变 +0.64（下一帧 +2.15）；
  - k=292–295：连续 +38/+36/+31° 新息把 `w` 从 **-1.41 拉到 +2.46 rad/s（反号）**，随后 0.25s 预测提前量把 `attack` 推到车右侧空地；
  - k=330：`innNrm=-40.6°` → `dW=-1.22`，`w` 由 -1.86 变 -3.08，`attack` 甩到 u=695（实板 u=847）。
- 试过的对策（未作为默认启用）：法向新息硬门控（丢整次法向）会让相位失去约束、pre_aim 增多；软限幅 `cap=10°` 在 test6 闭环有改善，但在 trace 064452 `tuned` 上把中位误差从 0.82° 拖差到 1.33°（高速转动需要相位修正），故未写入默认 EKF。
- 南理 pre_aim 边界跳（3s k=88、6s k=182、15s k=453 等 `armor→pre_aim` 绿框）仍是原版的窗口边界虚拟点，非真实板。

### C. 移动云台闭环仿真（回答"相机动起来是不是更飘"）
脚本 `test6/sim_gimbal_closed_loop.py` 与 `test6/render_test6_closedloop_video.py`：
相机绑在模拟云台上（tau=0.05s、vmax=6 rad/s、amax=80 rad/s²），每帧按当前云台 yaw 把世界系 3D 角点重新投影成像素（视频画面用精确纯 yaw 单应 warp），重跑 PnP→法向→Tracker→Pipeline，开火用南理完整 `ShootEvaluator`（模拟炮口当前实际 gy, gp）。
- `standard` 闭环结果：500 帧全 `ctrl`，**`ShootEvaluator` 放行 406/500（81.2%）**；在放行帧，**实际炮口方向（非指令方向）在弹着时刻与最近真实板的角误差中位 1.07°、p90 2.25°（<1.2° 56%、<2° 86%）**；下发指令单帧变化中位 **0.42°**、p90 1.54°、最大 6.36°。
- `tuned` 闭环结果：放行 74.4%，炮口弹着误差中位 1.42°/p90 3.57°。
- 关闭 pre_aim 跳边界（`use_pre_aim=False` 走修复后的 `none` 保持炮口）时：`standard` 开火率 81.4%、炮口误差 1.09°/2.40°、指令最大单帧跳 6.14°。
- **为什么闭环指令比固定机位画面看起来稳**：闭环里炮口在跟着转，画面上的 `attack` 落在准星附近（见 `test6_closedloop_h264.mp4`）；固定机位画面把云台本应转过的角度全部画成了像素横移，再叠加上述观测异常就显得一直甩。

### D. 仿真未覆盖、上实车必须补的风险（诚实声明）
1. 云台姿态变换原为纯 `Rz(yaw)`，无 pitch/roll。已在 `adapter.py` 新增 `set_R_gimbal2world(R_g2w)`（默认 None 时与原行为逐位一致，已单测差=0；`test_golden` ALL OK）。实测若云台 pitch=12°、roll=5°，旧 `Rz(yaw)` 转换会产生约 **0.46m** 的世界系 z 偏差。
2. `t_c2g`（相机相对云台旋转中心平移）仍按 0 处理，实车有杆臂外参时需标定并填上；闭环仿真也暂未做俯仰画面 warp、运动模糊、真实 `age_s` 逐帧测量（固定用了 73ms）和子弹初速实测误差（固定 15.5 m/s）。
3. test6 无真实标定内参（fx=1301.36 为借用值、畸变置 0），法向角镜像跳变与 PnP 深度噪声在这种假设下被放大；接实车前应在实车 IMU 四元数+标定内参+实测帧率下复测，并给法向角量测加基于分支连续性的约束（而不是全局 argmin）。
