#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include <stdint.h>

/* 新车机械参数：65 mm 车轮、169 mm 轮距、MC520P30 13 线霍尔编码器。 */
#define BOARD_WHEEL_DIAMETER_MM        (65.0f)
#define BOARD_TRACK_WIDTH_MM           (169.0f)
#define BOARD_ENCODER_CPR              (1560.0f) /* 13 * 30 * AB 四倍频 */

/* 安全缺省值。TB6612 与电机堵转电流余量较小，首次上电务必架空车轮。 */
#define BOARD_MOTOR_PWM_PERIOD         (1600U)
#define BOARD_MOTOR_DEFAULT_LIMIT      (650)
#define BOARD_MOTOR_SLEW_PER_10MS      (35)
#define BOARD_STALL_COMMAND_THRESHOLD  (250)
#define BOARD_STALL_MIN_COUNTS_10MS    (1)
#define BOARD_STALL_TIMEOUT_MS         (500U)

/*
 * 新车底盘方向约定：正命令和正编码器速度均表示车辆向车头前进。
 * 电机宏控制驱动输出是否相对TB6612通道逻辑取反；
 * 编码器SIGN宏控制正交查表增量映射到整车前进方向的符号。
 */
#define BOARD_MOTOR_LEFT_INVERTED      (1U)
#define BOARD_MOTOR_RIGHT_INVERTED     (0U)
#define BOARD_ENCODER_LEFT_SIGN        (1)
#define BOARD_ENCODER_RIGHT_SIGN       (-1)

/*
 * 六路灰度从车头看由右到左：
 * S0=PB25、S1=PB24、S2=PB20、S3=PA14、S4=PB18、S5=PB19。
 * 红外循迹模块检测黑线时输出低电平，白色底面输出高电平。
 * H题中S2/S3负责循迹，S0/S5只检测A点，S1/S4不参与控制。
 */
#define BOARD_LINE_SENSOR_COUNT        (6U)
#define BOARD_LINE_ACTIVE_LOW          (1U)
/* 六路探头实际检测点位于轮轴中心线前方 102 mm。 */
#define BOARD_LINE_SENSOR_AXLE_OFFSET_MM (102.0f)
#define BOARD_KEY_LONG_PRESS_MS        (1000U)
#define BOARD_KEY_DEBOUNCE_MS          (20U)

/*
 * X42S_V2.0B 普通脉冲输入版。
 * 电机为 1.8°，驱动器 MStep=256，因此每圈需要 200*256=51200 个脉冲。
 * 实车已确认原始方向相反，因此方向反相固定为 1。
 */
#define BOARD_X42_PULSES_PER_REV        (51200U)
#define BOARD_X42_DIR_INVERTED          (1U)
#define BOARD_X42_START_FREQUENCY_HZ    (500U)
#define BOARD_X42_CRUISE_FREQUENCY_HZ   (5000U)
#define BOARD_X42_ACCEL_HZ_PER_MS       (20U)
#define BOARD_X42_BALL_START_FREQUENCY_HZ  (5000U)
#define BOARD_X42_BALL_CRUISE_FREQUENCY_HZ (10000U)
#define BOARD_X42_BALL_ACCEL_HZ_PER_MS     (20U)
#define BOARD_X42_UART_ADDRESS           (1U)
#define BOARD_X42_QUERY_PERIOD_MS        (50U)
#define BOARD_X42_FEEDBACK_TIMEOUT_MS    (200U)

/* 摆杆机构中心距，单位 mm；水管角度以右端固定合页为旋转中心。 */
#define BOARD_PENDULUM_PIPE_MM          (286.0f)
#define BOARD_PENDULUM_OFFSET_MM        (21.0f)
#define BOARD_PENDULUM_LINK_MM          (36.0f)
#define BOARD_PENDULUM_CRANK_MM         (39.0f)
#define BOARD_PENDULUM_HINGE_X_MM       (247.0f)
#define BOARD_PENDULUM_HINGE_Y_MM       (58.0f)
#define BOARD_PENDULUM_START_DEG        (-7.91f)
#define BOARD_PENDULUM_MIN_DEG          (-5.0f)
#define BOARD_PENDULUM_MAX_DEG          (5.0f)
#define BOARD_PENDULUM_START_CDEG       (-791)
#define BOARD_PENDULUM_MIN_CDEG         (-500)
#define BOARD_PENDULUM_MAX_CDEG         (500)
#define BOARD_PENDULUM_STEP_CDEG        (10)
#define BOARD_PENDULUM_LEVEL_CDEG       (0)
#define BOARD_PENDULUM_LEVEL_DELAY_MS   (1000U)

/* 加速度前馈方向验证：先零偏采样 1 s，再执行 2 s 加速、2 s 匀速和 2 s 减速。 */
#define BOARD_PENDULUM_FF_ZERO_SAMPLES       (100U)
#define BOARD_PENDULUM_FF_STAGE_MS           (2000U)
#define BOARD_PENDULUM_FF_TARGET_SPEED_MM_S  (200)
#define BOARD_PENDULUM_FF_MAX_ANGLE_DEG      (2.0f)
#define BOARD_PENDULUM_FF_ACCEL_SIGN         (-1.0f)
#define BOARD_PENDULUM_FF_IMU_TIMEOUT_CYCLES (20U)

/*
 * H题第三问视觉滚球参数：
 * X=0为中心，左侧电机驱动端+5cm对应X=+50，右侧固定铰点端-5cm对应X=-50。
 * 正水管角会使钢球向右滚动，因此位置比例项在BallControl内部自动反向。
 */
#define BOARD_BALL_Q3_POSITIVE_X              (50)
#define BOARD_BALL_Q3_NEGATIVE_X              (-50)
#define BOARD_BALL_Q3_START_TOLERANCE_X       (10)
#define BOARD_BALL_Q3_REACH_TOLERANCE_X       (10)
#define BOARD_BALL_Q3_POSITIVE_FRAMES         (3U)
#define BOARD_BALL_Q3_SETTLE_MS                (300U)
#define BOARD_BALL_Q3_SETTLE_MAX_SPEED_UNIT_S  (15.0f)
#define BOARD_BALL_Q3_SETTLE_MAX_ANGLE_CDEG    (30)
#define BOARD_BALL_Q3_TIMEOUT_MS               (5000U)
#define BOARD_BALL_Q3_VISION_LOST_MS           (500U)
/* 新视觉标定下的第三问独立增益：降低推进并提高速度阻尼，避免端点往复振荡。 */
#define BOARD_BALL_Q3_KP_DEG_PER_UNIT          (0.030f)
#define BOARD_BALL_Q3_KD_DEG_PER_UNIT_PER_S    (0.035f)
#define BOARD_BALL_Q3_VELOCITY_FILTER_TAU_S    (0.100f)
#define BOARD_BALL_Q3_MAX_ANGLE_DEG             (1.5f)
#define BOARD_BALL_Q3_RESPONSE_DELAY_S          (0.320f)
#define BOARD_BALL_Q3_ACCEL_UNIT_S2_PER_DEG     (77.0f)
#define BOARD_BALL_Q3_SAFE_SPEED_RATIO          (0.85f)
#define BOARD_BALL_Q3_MAX_APPROACH_SPEED_UNIT_S (120.0f)
#define BOARD_BALL_Q3_MIN_EFFECTIVE_ANGLE_DEG   (1.1f)
/*
 * 第三问X=-50 mm位置的单车机械平衡角修正：目标切换到-50后全程叠加。
 * 不同小车的摆杆水平误差和安装偏差不同，换车后优先修改此值；正值表示水管角度增加。
 */
#define BOARD_BALL_Q3_NEGATIVE_BALANCE_BIAS_DEG (0.20f)
#define BOARD_BALL_Q3_STICTION_ENTER_SPEED      (2.0f)
#define BOARD_BALL_Q3_STICTION_EXIT_SPEED       (6.0f)
#define BOARD_BALL_Q3_STICTION_ENTER_DEADBAND_UNIT   (10.0f)
#define BOARD_BALL_Q3_STICTION_RELEASE_DEADBAND_UNIT (8.0f)
#define BOARD_BALL_Q3_STICTION_BOOST_STEP_DEG   (0.05f)
#define BOARD_BALL_Q3_STICTION_BOOST_INTERVAL_S (0.125f)
/*
 * 第三问复用行驶滚球控制已经验证的短窗口回归测速。
 * 远端阻尼比例保持1.0，第一阶段只验证测速与稳定保持，不改变原控制力度。
 */
#define BOARD_BALL_Q3_VELOCITY_WINDOW_S         (0.15f)
#define BOARD_BALL_Q3_VELOCITY_MIN_SPAN_S       (0.08f)
#define BOARD_BALL_Q3_VELOCITY_FILTER_ALPHA     (1.0f)
#define BOARD_BALL_Q3_STATIONARY_SPAN            (1.0f)
#define BOARD_BALL_Q3_BRAKE_START_ERROR         (12.0f)
#define BOARD_BALL_Q3_BRAKE_FULL_ERROR           (8.0f)
#define BOARD_BALL_Q3_BRAKE_FAR_SCALE            (0.55f)
#define BOARD_BALL_Q3_SETTLED_ENTER_ERROR         (5.0f)
#define BOARD_BALL_Q3_SETTLED_EXIT_ERROR          (8.0f)
#define BOARD_BALL_Q3_SETTLED_MAX_SPEED           (6.0f)
#define BOARD_BALL_Q3_SETTLED_CONFIRM_S           (0.30f)
#define BOARD_BALL_Q3_SETTLED_FAST_EXIT_SPEED    (15.0f)
#define BOARD_BALL_Q3_SETTLED_EXIT_CONFIRM_S      (0.15f)
#define BOARD_BALL_Q3_SETTLED_FAST_CONFIRM_S      (0.08f)
#define BOARD_BALL_Q3_SETTLED_HOLD_ANGLE_DEG      (0.0f)
/*
 * 第三问保守脱困：误差仍大且位置连续0.25 s几乎不变时，短时突破
 * 常规1.5°限角；移动3个视觉单位后立即平滑退回常规闭环。
 */
#define BOARD_BALL_Q3_ESCAPE_STALL_TIME_S         (0.25f)
#define BOARD_BALL_Q3_ESCAPE_POSITION_SPAN        (2.0f)
#define BOARD_BALL_Q3_ESCAPE_MIN_ERROR            (20.0f)
#define BOARD_BALL_Q3_ESCAPE_TRIGGER_ANGLE_DEG     (1.15f)
#define BOARD_BALL_Q3_ESCAPE_START_ANGLE_DEG       (1.6f)
#define BOARD_BALL_Q3_ESCAPE_STEP_DEG              (0.1f)
#define BOARD_BALL_Q3_ESCAPE_INTERVAL_S            (0.10f)
#define BOARD_BALL_Q3_ESCAPE_MAX_ANGLE_DEG         (2.0f)
#define BOARD_BALL_Q3_ESCAPE_RELEASE_MOTION        (3.0f)
#define BOARD_BALL_Q3_ESCAPE_RELEASE_BLEND_S       (0.20f)

/*
 * H题第四、五问平衡行驶参数：进入模式先收敛，按OK后立即计时并出发。
 * 底盘用2秒五次S曲线升至250mm/s；1500mm只锁存通过B时间，之后继续恒速行驶。
 * 加速阶段保持X=-2，进入匀速后用1秒五次曲线把小球目标平滑恢复到X=0。
 * 速度环输出另加每10ms变化5千分比的Q4专用限幅，手动急停仍立即生效。
 */
#define BOARD_Q4_START_BALL_TARGET_X         (-2.0f)
#define BOARD_Q4_CENTER_TOLERANCE_X          (3.0f)
#define BOARD_Q4_CENTER_MAX_SPEED_UNIT_S     (15.0f)
#define BOARD_Q4_CENTER_MAX_ANGLE_CDEG       (30)
#define BOARD_Q4_CENTER_SETTLE_MS            (300U)
#define BOARD_Q4_START_RAMP_MS               (2000U)
#define BOARD_Q4_BALL_TARGET_RETURN_MS       (1000U)
#define BOARD_Q4_CRUISE_SPEED_MM_S           (250.0f)
#define BOARD_Q4_MOTOR_SLEW_PER_10MS         (5.0f)
#define BOARD_Q4_PASS_B_MM                   (1500.0f)
/* Q5 latches pass-A from unwrapped IMU yaw only; the 001100 marker is not unique. */
#define BOARD_Q5_LAP_MIN_YAW_DEG             (345.0f)
#define BOARD_Q4_TIME_LIMIT_MS               (8000U)
#define BOARD_Q5_TIME_LIMIT_MS               (30000U)
#define BOARD_Q6_CAPTURE_TIME_MS              (500U)
#define BOARD_Q6_CAPTURE_MIN_SAMPLES          (8U)
#define BOARD_Q6_CAPTURE_MAX_SPAN_X           (6)
#define BOARD_Q6_READY_TOLERANCE_X            (3.0f)
#define BOARD_Q6_READY_MAX_SPEED_UNIT_S        (2.0f)
#define BOARD_Q6_READY_SETTLE_MS              (500U)
#define BOARD_BALANCE_LEVEL_BIAS_STEP_CDEG     (10)
#define BOARD_BALANCE_LEVEL_BIAS_MIN_CDEG      (-200)
#define BOARD_BALANCE_LEVEL_BIAS_MAX_CDEG      (200)
#define BOARD_Q4_FAULT_STOP_MS               (2000U)
#define BOARD_Q4_STOP_SPEED_MM_S             (10.0f)
#define BOARD_Q4_VISION_LOST_MS              (500U)
#define BOARD_Q4_IMU_TIMEOUT_CYCLES          (10U)
/*
 * 第四问独立中心反馈参数：降低位置增益、增加速度阻尼。
 * 当钢球停在中心死区外且反馈角不足以克服静摩擦时，从0.5度开始缓慢增强。
 * 常规 1.5° 输出近饱和且位置波动不超过 2 时，满足脱困条件后从 1.8° 逐步升至 3.0°。
 */
#define BOARD_Q4_BALL_KP_DEG_PER_UNIT        (0.016f)
#define BOARD_Q4_BALL_KD_DEG_PER_UNIT_PER_S  (0.035f)
#define BOARD_Q4_BALL_MAX_ANGLE_DEG           (1.5f)
#define BOARD_Q4_BALL_MAX_APPROACH_SPEED      (60.0f)
#define BOARD_Q4_BALL_MIN_EFFECTIVE_ANGLE_DEG (0.5f)
#define BOARD_Q4_BALL_STICTION_ENTER_SPEED    (2.0f)
#define BOARD_Q4_BALL_STICTION_EXIT_SPEED     (6.0f)
#define BOARD_Q4_BALL_STICTION_DEADBAND_UNIT  (5.0f)
#define BOARD_Q4_BALL_STICTION_RELEASE_DEADBAND_UNIT (5.0f)
#define BOARD_Q4_BALL_STICTION_BOOST_STEP_DEG (0.05f)
#define BOARD_Q4_BALL_STICTION_BOOST_INTERVAL_S (0.125f)
#define BOARD_Q4_BALL_ESCAPE_STALL_TIME_S     (0.8f)
#define BOARD_Q4_BALL_ESCAPE_POSITION_SPAN    (2.0f)
#define BOARD_Q4_BALL_ESCAPE_MIN_ERROR        (5.0f)
/* 保持原实现：只有常规1.5°输出近似饱和时才允许Q4/Q5脱困。 */
#define BOARD_Q4_BALL_ESCAPE_TRIGGER_ANGLE_DEG (1.499f)
#define BOARD_Q4_BALL_ESCAPE_START_ANGLE_DEG  (1.8f)
#define BOARD_Q4_BALL_ESCAPE_STEP_DEG         (0.1f)
#define BOARD_Q4_BALL_ESCAPE_INTERVAL_S       (0.1f)
#define BOARD_Q4_BALL_ESCAPE_MAX_ANGLE_DEG    (3.0f)
#define BOARD_Q4_BALL_ESCAPE_RELEASE_MOTION   (3.0f)
#define BOARD_Q4_BALL_ESCAPE_RELEASE_BLEND_S  (0.3f)
#define BOARD_Q4_BALL_VELOCITY_WINDOW_S       (0.15f)
#define BOARD_Q4_BALL_VELOCITY_MIN_SPAN_S     (0.08f)
#define BOARD_Q4_BALL_VELOCITY_FILTER_ALPHA   (0.70f)
#define BOARD_Q4_BALL_STATIONARY_SPAN         (1.0f)
#define BOARD_Q4_BALL_BRAKE_START_ERROR       (30.0f)
#define BOARD_Q4_BALL_BRAKE_FULL_ERROR        (8.0f)
#define BOARD_Q4_BALL_BRAKE_FAR_SCALE         (0.4f)
#define BOARD_Q4_BALL_SETTLED_ENTER_ERROR     (5.0f)
#define BOARD_Q4_BALL_SETTLED_EXIT_ERROR      (5.0f)
#define BOARD_Q4_BALL_SETTLED_MAX_SPEED       (6.0f)
#define BOARD_Q4_BALL_SETTLED_CONFIRM_S       (0.30f)
#define BOARD_Q4_BALL_SETTLED_FAST_EXIT_SPEED (15.0f)
#define BOARD_Q4_BALL_SETTLED_EXIT_CONFIRM_S  (0.15f)
#define BOARD_Q4_BALL_SETTLED_FAST_CONFIRM_S  (0.08f)
#define BOARD_Q4_BALL_SETTLED_HOLD_ANGLE_DEG  (0.0f)
#define BOARD_Q4_FEEDFORWARD_SIGN            (1.0f)
#define BOARD_Q4_FEEDFORWARD_GAIN            (0.90f)
#define BOARD_Q4_FEEDFORWARD_MAX_ANGLE_DEG   (2.0f)
#define BOARD_Q4_TOTAL_MAX_ANGLE_DEG         (5.0f)
#define BOARD_Q4_YAW_DIFFERENTIAL_RATIO      (0.45f)

/* ICM42688P 模块安装方向：传感器 +X 向左，+Y 向后，+Z 向上。 */
#define BOARD_IMU_WHO_AM_I             (0x47U)
#define BOARD_OLED_ADDRESS_PRIMARY     (0x3CU)
#define BOARD_OLED_ADDRESS_SECONDARY   (0x3DU)

#endif
