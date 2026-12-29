# ARCHITECTURE — 数据流与模块职责

## 主循环（autoaim/app/live_simfire_best.py）

```
camera(Daheng) → detector(ONNX/TensorRT) → PnP(角点→距离/方位)
      → 目标锁定 TargetLock：给初始 best/locked_id
      → OptModelSpinPlanner：(model_spin 模式)
            select() 选槽位  →  lead() 预测弹着时刻方位  →  hold() 丢检短时保持
      → 中心伺服（增量式 P+D 外环，200Hz pacer 下发）
            yaw: servo_aim_des → cs_track_des（绝对目标直控）
            pitch: c_err_pitch → slew限速 → LPF → 死区/冻结门控 → c_dpitch
      → AbsTargetAccumulator（绝对角累计 + 出口硬限速 + 预同步）
      → SerialLink → C 板（fire 由逐板门控决定：fire_enable=1 且判准才发 1，推弹由 C 板上升沿+发射档执行；fire_delay_s 整体延时波形）
      → 同步跑 SimFireEngine（仿真发弹，只统计不算真弹）
      → trace JSONL + 网页预览（/a /b /view/c）
```

## 模块清单

### core/ — 类型、协议、几何
| 模块 | 职责 |
|---|---|
| types.py | Frame / Detection / Pose / GimbalState / AimCommand / TraceRow |
| protocol.py | 串口帧编解码 v1.3（14B，CRC16）、流解析 |
| pnp.py | 角点顺序、四边形合法性、PnP 解算（IPPE） |
| ballistics.py | 弹道表/飞行时间 |
| yaw_filter.py | YawSmoother（α-β）与 KalmanSmoother（CV 卡尔曼） |
| aim_optimized.py | 弹着点重建/发射角解析解（供 simfire/league_sim） |
| safety.py | FireGate / PowerInterlock（仿真/离线用） |

### vision/ — 相机与检测
| 模块 | 职责 |
|---|---|
| camera.py | Daheng 相机、Synthetic/Video/OpenCV 视频源 |
| detector.py | OnnxDetector（CPU/CUDA/TRT）、ThresholdDetector、包装入口 |
| real_vision.py | 曝光感知去模糊/角点精修前端包装（`--live-deblur`） |
| deblur.py | 运动模糊 PSF、维纳/RL 去卷积、角点精修 |
| armor_art.py | 合成装甲板贴图（仿真/测试用） |
| detection_model.py | 轻量检测模型（league_sim 用） |

### control/ — 下发、链路、时序
| 模块 | 职责 |
|---|---|
| serial_link.py | 串口收发、绝对/增量角度协议、状态反馈 |
| command_tx.py | 旧的下发器（非 center_servo 路径） |
| delta_pacer.py | 固定节拍下发线程（200Hz）、AbsTargetAccumulator（限速/预同步/assert） |
| track_governor.py | 跟踪状态机（TRACK/COAST/LOST）与阻尼项 |
| exposure_sync.py / exposure_calib.py | 曝光-编码器对齐自校准、自动曝光标定 |
| live_follow.py | 公共工具（trace 写入、录制、视频封装、绘图工具） |
| live_timeline.py | 网页 /view/c 时序实时线 |
| capture_recorder.py | 原始帧/发火事件采集录制 |

### predict/ — 预测与仿真
| 模块 | 职责 |
|---|---|
| model_spin.py | 11D 整机轨道 EKF + 槽位选择（model_spin 核心） |
| opt_lead.py | OptModelSpinPlanner：model_spin + 健康监控 + lead 速率限幅 + 低速方向预瞄 |
| prediction_core.py / motion_prediction.py | 旋转/移动分离预测、谐波外推、ServoLeadPredictor、AntiGyroMoveOverlayPredictor |
| target_lock.py | 目标跟踪 ID 管理（漏检宽限、切换判定） |
| league_sim.py / gimbal_sim.py / simfire.py | 仿真世界模型、弹道积分、命中判据 |
| planner.py / predictor.py / cyclic_path.py | 旧通用规划器/预测器/周期路径（保留给 league_sim） |

### app/ — 入口与参数
| 模块 | 职责 |
|---|---|
| opt_live_entry.py | 真机入口（run_with_capture → live_simfire_best.main） |
| live_simfire_best.py | 主程序（参数解析、主循环、伺服、发弹门控、trace） |
| tune_defaults.py | 固化热参默认表 TUNE_DEFAULTS |

## 关键伺服链路（pitch）

1. `c_err_pitch = degrees(atan2(cy - vc, fy))`（像素误差）
2. 热参 `pitch_err_slew_dps`（1.5°/s）对误差 slew 限速，抑制切板阶跃
3. 一阶低通 `pitch_servo_lpf_tau_s`（0.25s）
4. 补偿：`e_p_ref = ctrl + pitch_drop_comp + pitch_aim_bias`
5. 死区 `pitch_deadband_deg`（0.16）：|e|≤死区时 P 与 D 均置 0（治缓慢上仰）
6. 切板冻结：切板后 `pitch_switch_hold_s`（0.10s）或单帧误差跳变 > `pitch_step_gate_deg` 时 c_dpitch=0
7. `pitch_ki=0`、`pitch_ff_scale=0`：无积分、无前馈

## 已移除内容

- 旧预测器类：`_SpinStableLead`、`_AzTrack`、`_SmoothLockLead`、`_CarEKFPlanner`、`_CycleOrbitLock`、`_StickyLeadLock`（真机固定 model_spin，模式切换分支一并删除）
- 死模块：`live_simfire.py`、`metrics.py`、`pipeline.py`、`hero_sim.py` 等 14 个入口闭包外的文件
- 旧脚本与配置快照、AppleDouble `._*` 文件、`.bak*`、`version_archive`
