# 更新日志

## 01　导引卡尔曼协方差更新

- 解决日期　2026-12-24
- 位置　h750/guidance.c 的 kf2_update
- 原因　先覆盖 P01 再用于更新 P11，使角速度和径向速度的估计方差偏大。
- 解决办法　更新 P11 时保留预测的 P01，随后用 R/S 同步缩放其余两项。
- 验证　tests/test_guidance_kf.c 对视线和距离各做 400 次更新，逐项对照双精度参考值，并检查协方差半正定。

## 02　小光斑背景噪声计算

- 解决日期　2026-12-24
- 位置　h750/green_detector.c 的 snr_accept
- 原因　背景均值先取整再平方，灰度 100 和 101 各半时把方差 0.25 算成 100。
- 解决办法　用 64 位整数保留样本数作分母，对比度通过绝对门槛和噪声下限后再比较平方。
- 验证　tests/test_snr_synthetic.c 验证 2×2 绿点在均匀和交替背景上的检出、高噪声拒绝及 25 级对比度边界。

## 03　画面边角单像素误检

- 解决日期　2026-12-24
- 位置　h750/green_detector.c 的 detect_region 和 small_scan，tools/param_schema.py
- 原因　中值滤波复制边界后可能留下一个亮点，主流程只看信噪比，未执行兜底路径的面积下限。
- 解决办法　两条路径统一使用 DART_DET_SMALL_AREA_MIN，默认拒绝不足 3 像素的区域，同步调参说明。
- 验证　tests/test_rgb_detector.c 覆盖四个角和画面内部的双像素噪点，并确认贴角的 2×2 光斑仍通过。

## 04　旧相机帧倒序进入制导

- 解决日期　2026-12-24
- 位置　h750/camera_slots.h 的 cam_take_newest、h750/camera.c 的 camera_take 和 h750/main.c 的 guide_tick
- 原因　取最新帧后旧槽仍就绪，下一次取帧可能回退，制导又把非正时间差替换为 20 ms。
- 解决办法　取帧时释放并统计过时槽，拒绝重复和倒序时间戳。制导入口也拒绝非正帧间隔，首帧仍用默认间隔。
- 验证　tests/camera_slot_sim.c 验证 820/840 ms 双帧、排空、重复时间戳、旧帧拒绝、槽位保护和微秒回绕。

## 05　手动录像意外启动制导

- 解决日期　2026-12-24
- 位置　h750/main.c 的 process_frame、h750/guidance.h 的 guide_session_enabled
- 原因　手动和自动录像共用 RECORDING，手动开始录像后同样会到达接管延时。
- 解决办法　下发前同时检查本次是自动模式、已触发且处于录制中。手动录像继续执行识别和记录。
- 验证　tests/test_guidance_control.c 验证手动、触发前、录制结束及上次自动触发标志残留的组合。

## 06　两板发射触发不同步

- 解决日期　2026-12-24
- 位置　common/auto_record.h、common/protocol.h、f103/flight_control.h 的 f103_launch_step、h750/main.c 的 drain_imu、tools/param_schema.py
- 原因　F103 按 20 个样本计数，H750 按经过 20 ms 判定。独立判定还会受到丢包及配置分离的影响。
- 解决办法　正常模式由 F103 在自动就绪后用统一的时间、阈值和采样有效性判据确认触发。利用现有 IMU 标志位持续传递结果，调试和旧版保留 H750 本地记录判定。调参工具将持续时间变更关联两板。
- 验证　tests/test_flight_control.c 检查 19/20 ms、断档、回绕、就绪前、丢失触发包与调试模式。tests/test_param_tuner.py 检查调参联动。

## 07　无效 IMU 样本进入控制

- 解决日期　2026-12-24
- 位置　f103/main.c 的 TIM3_IRQHandler、f103/flight_control.h 的 f103_flight_step、h750/main.c 的 USART3_IRQHandler
- 原因　控制仅看上电时的传感器状态，SPI 失败时清除的样本有效位没有参与反馈判断。
- 解决办法　将正常模式的控制计算集中到主机可测的单步函数。采样出错、缺少任一传感器有效位或读取超时立即回中，清除滤波与积分并打断尚未完成的触发计时。已确认的会话可在有效采样恢复后继续。H750 日志保留坏样本，导引快照跳过它。
- 验证　tests/test_flight_control.c 覆盖坏加速度、缺少有效标记、SPI 错误、读取超时以及滚转和导引两条路径的回中。

## 08　记录结束后残留的控制状态

- 解决日期　2026-12-24
- 位置　f103/flight_control.h 的 f103_recorder_change 和 f103_flight_step、f103/main.c 的 process_link、h750/main.c 的 close_session
- 原因　只在 LED 5 期间强制中立，未清除触发锁存、滚转积分和导引缓存。错误结束及排空旧帧时还可能继续控制。
- 解决办法　开始保存前先通知 F103，收尾帧只记录。离开自动就绪和录制窗口、心跳超时或切回新就绪窗口时清除会话。无新触发不再接管，过期指令也失效。
- 验证　tests/test_flight_control.c 覆盖保存、完成、故障、USB、准备、失联、同周期状态切换、迟到包以及新一轮独立触发。

## 09　丢目标后零速反馈仍使舵面偏转

- 解决日期　2026-12-24
- 位置　h750/guidance.c 的 guide_step、h750/guide_wire.h、common/protocol.h、f103/flight_control.h 的 f103_guide_packet 和 f103_flight_step
- 原因　零角速度仍会产生陀螺反馈，无法同时表达机械中立。
- 解决办法　保留跟踪包，新增空载荷回中包。没有可保持的跟踪指令或超过保持时长时持续请求回中，F103 绕过两个反馈环。收到有效目标可重新跟踪。正常固件升为 F103 2.2.0-normal 和 H750 2.5.0-green-ekf，须配套更新。
- 验证　tests/test_guide_wire.c 使用真实编解码验证未见目标、零速跟踪、300 ms 边界、回中、非法包、重获与超时。

## 10　滚转与导引交接时脉宽跳变

- 解决日期　2026-12-24
- 位置　f103/flight_control.h 的 f103_flight_step、f103/control_mode.h 的 f103_slew_toward
- 原因　进入导引时清零偏置，超时后又直接写入滚转输出，两个方向都绕过导引斜率限制。
- 解决办法　沿用上一周期写入的四路偏置，逐路限制交接变化量。回退完成后恢复原滚转环响应。显式回中、采样错误和会话结束仍直接回中。
- 验证　tests/test_flight_control.c 从超过 150 µs 的滚转偏置进入导引，检查超时回退、过渡中重新接管、四路汇合及结束回中。
