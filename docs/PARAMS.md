# PARAMS — 固化热参清单

来源：`config/aa_tune_model_spin_best.json` 运行值 + 代码内默认值，已写入 `autoaim/app/tune_defaults.py::TUNE_DEFAULTS`。

> 2026-12-30 05:45 核对：`TUNE_DEFAULTS` 50 键与 `config/aa_tune_model_spin_best.json` 同名键值完全一致；JSON 另含 30 个旧热参键（旧模式遗留、当前 model_spin 代码不读取，保留仅作历史记录）。

| 键 | 值 | 含义 |
|---|---|---|
| `cam_lag_ms` | `65.0` | 曝光-编码器对齐补偿 ms（实测最优 55~78ms） |
| `fire_delay_s` | `0.25` | fire 波形整体延时 s（2026-12-30 05:00 由 0.2→0.25，弹着偏右修正） |
| `fire_dwell_s` | `0.012` | fire 满足最短驻留 s |
| `fire_enable` | `1.0` | 发弹总开关（1=允许视觉判准发 fire，仅限非安全模式） |
| `fire_lead_s` | `0.45` | 停用（fire_use_pred_gate=0 时不生效） |
| `fire_min_pulse_s` | `0.15` | fire 最小脉冲 s |
| `fire_pb_tlead_s` | `0.45` | 每板独立门控提前量 s（2026-12-30 04:55 由 0.952→0.45，解除 yaw 门控几乎不满足） |
| `fire_pb_yaw_deg` | `0.85` | 每板独立门控 yaw 误差阈值 deg |
| `fire_per_board` | `1.0` | 每板独立判准开关（1=开） |
| `fire_pitch_deg` | `0.3` | pitch 误差阈值 deg |
| `fire_pos_deg` | `0.5` | 位置误差阈值 deg |
| `fire_pred_deg` | `1.5` | 预测门控阈值 deg（仅 fire_use_pred_gate=1） |
| `fire_rearm_guard_s` | `0.45` | 推弹后冷却解锁时间 s |
| `fire_use_pred_gate` | `0.0` | 相位预测发弹门控开关（0=关） |
| `fire_yaw_deg` | `0.8` | yaw 误差阈值 deg |
| `gov_kp` | `0.0` | yaw 软着陆覆盖系数（0=用启动参数） |
| `mode` | `'model_spin'` | 预测模式（真机固定 model_spin） |
| `ms_adaptive_v1` | `200.0` | 自适应车心过程噪声系数 |
| `ms_l_comp_s` | `0.01` | 发送+电机群延迟补偿 s |
| `ms_lead_max_rate_dps` | `32.0` | 非切板目标速率上限 deg/s |
| `ms_lead_obs_guard_deg` | `5.0` | lead 离最近观测最大偏差 deg |
| `ms_max_orient_deg` | `45.0` | 槽位朝向角窗口 deg |
| `ms_reanchor_err_deg` | `6.0` | 观测/模型失配重锚阈值 deg |
| `ms_reanchor_hold_s` | `0.2` | 失配持续重锚时间 s |
| `ms_sel_min_hold_s` | `0.2` | 选中槽位最短驻留 s |
| `ms_stick_deg` | `1.0` | 槽位滞回优势 deg |
| `ms_v1` | `0.2` | 车心位置加速度过程噪声 |
| `ms_v2` | `0.1` | 公转角加速度过程噪声 |
| `opt_adapt_en` | `0.0` | 弹着落点闭环自适应开关（0=关） |
| `opt_adapt_gain` | `0.5` | 自适应步长增益 |
| `opt_adapt_min_n` | `8.0` | 触发自适应最少弹数 |
| `opt_adapt_period_s` | `6.5` | 自适应周期 s |
| `opt_adapt_v_mm_per_deg` | `110.0` | v_mm 每度换算 mm/deg |
| `ov_box_alpha` | `0.55` | 框不透明度 |
| `ov_cross_alpha` | `0.5` | 十字不透明度 |
| `ov_cross_scale` | `1.0` | 十字长度倍率 |
| `ov_style` | `1.0` | 叠加样式版本 |
| `pitch_aim_bias_deg` | `-1.4` | pitch 瞄准偏置 deg（真机标定 -1.4） |
| `pitch_deadband_deg` | `0.16` | pitch 死区 deg（P 与 D 同时受约束，0.16） |
| `pitch_err_slew_dps` | `1.5` | pitch 伺服误差 slew 限速 deg/s（1.5） |
| `pitch_ff_scale` | `0.0` | pitch 模型速度前馈系数（0=关） |
| `pitch_i_deadband_deg` | `0.03` | pitch 积分死区 deg |
| `pitch_i_max_deg` | `0.1` | pitch 积分上限 deg |
| `pitch_ki` | `0.0` | pitch 积分速率（0=关） |
| `pitch_servo_lpf_tau_s` | `0.25` | pitch 伺服输入一阶低通时间常数 s |
| `pitch_step_gate_deg` | `0.25` | 单帧 pitch 误差跳变门限 deg（切板保护） |
| `pitch_switch_hold_s` | `0.1` | 切板冻结保持 s |
| `sim_spin_dps` | `0.0` | 窗口B强制转速覆盖（0=自动） |
| `slew_rad_s` | `0.5` | yaw 出口限速 rad/s |
| `yaw_track_bias_deg` | `2.42` | yaw 弹着横向偏置 deg（真机 2.42） |
