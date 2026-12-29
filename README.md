# RMUL 2026 自瞄视觉系统（ASTRA）

> 队伍：ASTRA · 赛事：RoboMaster 机甲大师超级对抗赛（RMUL 2026）· 平台：装甲板四板识别自瞄（42.5mm 大弹丸）
> 版本：RMUL_bigvision_26（2026-12-30 定版）· 配套电控固件：`heavyengineer_ammo` 仓库（`Astra-v1.3`，C 板 STM32F407）
> **本仓库仅发布设计文档、测试报告、日志、视频与历史记录，不包含源代码。**

---

## 1. 核心成果（一眼看）

| 指标 | 结果 | 证据 |
|---|---|---|
| **3m 定点旋转靶（规则场景 1）** | 0.45 / 0.50 / 0.60 转/s 均为 **10/10（100% 命中）**；10 rad/s 压力档 8/10 | `results/REPORT_30shot.md` 第 2 节、`results/figs/final_S1_impacts.png`、`results/videos/sim_rule1_3m_0.5rps_pip_h264.mp4` |
| 规则场景 2（5m 往复+自转+双遮挡） | 平速巡航 `trap` 4 种子合计 **21/33（63.6%）**，单种子最好 8/8（100%），**0 撞挡板**；正弦 `sine` 0/0 | `results/REPORT_30shot.md` 第 3 节、`results/data/rule2_multiseed_verify.json` |
| 20 场景矩阵（30 发/场景，新轨道几何 r=0.32m） | 纯旋转类 4 组均 **30/30（100%）**；高速平移/耦合/10m 类 10%~86.7%（如实列出） | `results/REPORT_30shot.md` 第 4 节、`results/data/final_matrix20_r032.json` |
| 真机跟踪误差（重构版 NEW，trace 064400/064452） | 稳态 spin 段中位 **0.52° / 0.80°**，p90 1.50° / 2.51°；全段中位 0.55° / 0.83° | `logs/sp25_port_results_final.txt` |
| 真机实弹（2026-12-30 04:55 后） | 开火间隔中位 **1.16~1.20 s**；弹着横向距车心约 **-2 mm @3.05 m**；俯仰稳态 std 0.07° 级 | `history/journal_2026-12-30.md` 02:43~05:00 条 |

> 口径说明：100% 命中率指**仿真规则场景 1**（统一弹道模型 v0=15 m/s、含曝光/机械延迟抖动与初速散布、60 s 限 10 发、预留 100 热量）。真机实测数据以跟踪误差、开火间隔、弹着偏差分项给出，不混用两种口径。

---

## 2. 系统组成（高层）

```
相机(Daheng 130fps) → 装甲板检测(ONNX/TensorRT) → PnP 解算(3D 位姿)
      → 目标锁定与多板槽位管理(11D 轨道 EKF：车心/公转/自转/半径)
      → 弹着时刻预测 + 逐板选板门控
      → 云台中心伺服(yaw 绝对目标直控 + pitch 误差伺服：限速→低通→死区/切板冻结)
      → 串口 14B 帧 → C 板固件(位置直控 MIT 环 + 重力前馈 + 发射上升沿门控)
      → 仿真发弹引擎(只统计) + trace 记录 + 实时线
```

- 与电控的接口：USART1 115200 8N1，下行目标帧 `CMD=0x01`（yaw/pitch 绝对角 int16×1e-4 rad、fire 位、flags bit3=目标存在），上行状态帧 `CMD=0x81`；协议细节见电控仓库 `docs/上位机串口协议.md`。
- 本程序只在视觉侧判断"能否打准"并发 fire；是否真正推弹由 C 板决定（fire 上升沿 + 发射档 + 冷却/刹车/空转屏蔽，见电控仓库 `docs/发射控制.md`）。

---

## 3. 关键参数（2026-12-30 定版，已固化进代码默认表）

| 参数 | 值 | 说明 |
|---|---|---|
| `fire_enable` | 1.0 | 允许视觉按门控发 fire（仅在非安全模式） |
| `fire_per_board` | 1.0 | 逐板独立判准开关 |
| `fire_pb_tlead_s` | 0.45 s | 逐板门控提前量（04:55 由 0.952 改来，原值使 yaw 判据几乎不满足） |
| `fire_pb_yaw_deg` / `fire_pitch_deg` / `fire_pos_deg` | 0.85° / 0.3° / 0.5° | 逐板 yaw / pitch / 位置误差阈值 |
| `fire_rearm_guard_s` | 0.45 s | 推弹后冷却解锁 |
| `fire_delay_s` | 0.25 s | fire 波形整体延时（05:00 由 0.20 改来，弹着偏右修正） |
| `fire_min_pulse_s` / `fire_dwell_s` | 0.15 s / 0.012 s | fire 最小脉宽 / 最短驻留 |
| `yaw_track_bias_deg` | 2.42° | yaw 弹着横向偏置（真机标定；正→弹着左移） |
| `pitch_aim_bias_deg` | -1.4° | pitch 瞄准偏置（弹道补偿：准星低于板心约 1° 属正常） |
| `pitch_deadband_deg` | 0.16° | pitch 死区（P 与 D 同时受约束） |
| `pitch_err_slew_dps` | 1.5°/s | pitch 误差 slew 限速（抑制切板阶跃） |
| `pitch_servo_lpf_tau_s` | 0.25 s | pitch 伺服输入一阶低通时间常数 |
| `pitch_switch_hold_s` / `pitch_step_gate_deg` | 0.10 s / 0.25° | 切板冻结保持 / 单帧跳变门限 |
| `cam_lag_ms` | 65 ms | 曝光-编码器对齐补偿 |
| `slew_rad_s` | 0.5 rad/s | yaw 出口硬限速 |

完整 50 键固化表见 `docs/PARAMS.md`；历史快照见 `history/rb_opt_live_config_20261230_*.json`。

---

## 4. 安全边界

- **角度软限位**：yaw ∈ [-48.13°, 45.84°]，pitch ∈ [18.33°, 73.34°]；出口硬限速 yaw 0.5 rad/s、pitch 1.0 rad/s。
- **角度比例安全阀**：串口 `state_pitch_scale / pitch_tx_scale` 偏离 1.0 默认拒绝启动。
- **fire 门控**：仅当逐板门控（yaw/pitch/位置/新鲜度）同时满足且 `fire_enable=1` 才发 fire=1；持续高电平不会连发（电控只认上升沿）。
- **目标丢失**：丢检超过宽限即回退到观测方向兜底/盲守限幅，不追残差；C 板侧 300 ms 无目标帧判离线。
- **版本留存**：每次改动前先 `save_version.sh <标签>` 留快照（历史版本在 `history/` 与 Bruce 本机 `version_archive/`）。

---

## 5. 仓库内容（发布部分）

```
RMUL_bigvision_26/
├── README.md / README.pdf      总览（本文件）
├── docs/
│   ├── ARCHITECTURE.md         数据流、模块职责、pitch 伺服链路
│   └── PARAMS.md               固化热参清单（50 键）
├── results/
│   ├── REPORT_30shot.md        规则场景 1/2 + 20 场景矩阵 + bug 修复记录
│   ├── TEST6_RESULTS.md        视频仿真链路验证与算法改动记录
│   ├── data/                   final_matrix20_r032.json、rule2_multiseed_verify.json
│   ├── figs/                   S1 与 20 场景落点散布图、场景 2 布置图
│   └── videos/                 6 段仿真/测试视频（H.264，含画中画）
├── logs/                       真机跟踪误差对比、GPU 检测采样、录屏日志
├── history/                    2026-12-29/30 调参日志与 5 份配置快照
└── config/
    ├── competition_live.yaml   真机配置（相机/内参/外参/检测/串口）
    └── aa_tune_model_spin_best.json  定版热参（与固化表一致）
```

**不发布内容**：源代码（自瞄主程序与仿真/评测脚本）、`references/`（外校开源项目，版权归原作者，仅本地留档）、运行环境部署脚本、模型权重、历史 version_archive 原始包。

---

## 6. 真机调参时间线（2026-12-30）

| 时间 | 改动 | 结果 |
|---|---|---|
| 02:43~02:48 | `pitch_aim_bias -1.4`、`yaw_track_bias 2.42`、`fire_delay 0.2`（弹着优先口径） | 发弹时车心-枪口横向偏角 med +0.04°（≈-2 mm@3.05 m） |
| 02:51~03:00 | 俯仰切板假误差治理：`pitch_servo_lpf_tau_s=0.25`、切板冻结 0.10 s、`pitch_step_gate_deg 2.0→0.25` | `state_pitch` std 0.125°→0.071°，峰峰 0.68°→0.35° |
| 03:01~03:56 | 提帧率尝试（曝光/帧率/ROI），主循环 67→78fps 后回退原配置 | 保持 EXPOSURE 7500 / FPS 130 / GAIN 32 / 全图 |
| 04:15~04:25 | `pitch_err_slew_dps=1.5` + D 项纳入 pitch 死区（0.16°） | 缓慢上仰与突然下拉消失（80 s 内 `sum c_dpitch=0`） |
| 04:54~05:00 | `fire_pb_tlead_s 0.952→0.45`、`fire_delay_s 0.20→0.25`、`fire_pb_yaw_deg 0.85`、`fire_rearm_guard_s 0.45` | 开火间隔中位 1.16~1.20 s；规则场景证据见 `results/` |

---

## 7. 已知限制（如实）

1. 变速/持续平移/耦合场景命中率低（20 场景矩阵中 23.3%~86.7%）：0.44 s（机械+飞行）提前量内横向加速度 1.2~1.5 m/s² 会产生 12~15 cm 二阶偏差，属当前模型能力边界；正弦场景未打出有效命中。
2. 真机俯仰在切板瞬间仍有 ≤0.35° 峰峰残晃（已由 LPF + 冻结+ slew 抑制，未完全消除）。
3. 主循环帧率受 Python 后处理限制（全图 ~62–67 fps，ROI ~78 fps），推理约 5.3 ms/帧；保持 Python 实现，未换语言。
4. 逐板门控对"偏右相位"仍靠阈值屏蔽（`fire_pb_yaw_deg=0.85`），未实现严格"隔一块打一块"选板。

---

## 8. 版本与恢复

- 定版时间：2026-12-30 05:00（最后热参写入 `fire_delay_s=0.25`、`fire_pb_tlead_s=0.45`）。
- 旧版本：Bruce 本机 `rb_opt_live/version_archive/` 独立快照目录；本仓库 `history/` 保留 5 份配置快照（02:30 carcenter → 03:00 final）。
- 本地完整备份（含源码与 `references/`，不发布）：`F:/astra/code/6/RMUL_bigvision_26_backup_20261230_0615/` 与原始副本 `autoaim_clean_20261230_orig/`。

## 9. 致谢与参考

设计阶段参考过以下外校开源项目（版权归原作者，源码仅本地留档不发布）：同济大学 SuperPower `sp_vision_25`、南京理工大学 `rmcs_auto_aim_v2`、中国石油大学（华东）RPS `auto_aim_rps26`、华南师范大学 `rm_auto_aim`、上海交通大学 `rm.cv.fans`、辽宁科技大学 COD `sentry-auto-aim`。
