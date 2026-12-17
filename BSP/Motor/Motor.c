//
// Created by blin on 2026/3/7.
//
/**
* @file motor.c
 * @brief 电机指令处理模块
 *
 * 本模块提供电机指令处理功能：
 * - motor_init()：电机初始化，初始化流程包括电机参数设置、
 * - motor_run()：启动电机，并设置绝对目标位置
 * - motor_position_control_snf()：
 * - motor_emergency_stop_all()：紧急停止所有电机
 *
 */
#include "Motor.h"

#include "math.h"
#include <stdio.h>
#include "usart.h"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "X_V2.h"
#include "CR/SDM.h"
#include "Robot/Robot.h"

// 创建电机与电机反馈数据结构体
MotorFeedback motor_feedback[MOTOR_NUM];
GlobalMotor global_motor[MOTOR_NUM];

//电机初始化函数
/* 绕线轮直径 (mm): 电机轴直驱绕线轮, 可用 -DMOTOR_PULLEY_DIAM_MM=... 覆盖。
 * 转一圈的丝位移 = π×D ≈ 47.12mm, 由 Pulley 结构体按需换算。 */
#ifndef MOTOR_PULLEY_DIAM_MM
#define MOTOR_PULLEY_DIAM_MM   15.0f
#endif

void motor_init()
{
	// 初始化电机相关参数
	for (int i = 0; i < MOTOR_NUM; i++)
	{
		global_motor[i].id = MOTOR_ID + i;
		global_motor[i].stepper_motor.daocheng = 1; // 丝杠导程 (mm/圈); 绕线轮机构见 pulley
		global_motor[i].stepper_motor.xifen = 256; // 平滑控制
		global_motor[i].stepper_motor.step_angle = 1.8; // 步距角
		global_motor[i].stepper_motor.target_vel = 3; // 默认线速度 mm/s
		global_motor[i].stepper_motor.current_vel = 10;
		/* 绕线轮: D = 15mm, 转一圈丝位移 = π×15 ≈ 47.12mm */
		global_motor[i].pulley.diameter = MOTOR_PULLEY_DIAM_MM;
		/* 最大线速度 (mm/s); 按绕线轮周长折算转速 = vel_max × 60 / 47.12 */
		global_motor[i].vel_max = 5;
		global_motor[i].current_acc = 0; // 由于位移量较小，为提高响应速度，直接启动，不做加减速处理 (0-255)
	}
}

/**
 *
 * @param addr : 电机地址
 * @param enable : 电机是否使能
 */

void motor_enable(uint8_t addr,bool enable)
{
	// 更新电机状态，(电机使能状态 0x02)
	X_V2_En_Control(addr, enable, 0);
}

/**
  * @brief 启动步进电机，并达到指定位置（带限制条件）
  * @param idx: 电机索引
  * @param vel 速度值, mm/s
  * @param target: 目标位置(绝对位置), mm
  * @param snf: 同步标志位，true同步
  */
void motor_run(int idx, float vel, float target, uint8_t snf) {

	// ==================== 执行控制 ====================
	const uint16_t xifen = global_motor[idx].stepper_motor.xifen;
	const float daocheng = global_motor[idx].stepper_motor.daocheng;
	const double step_angle = global_motor[idx].stepper_motor.step_angle;
	// 方向确定
	const int dir = target > 0 ? 0 : 1;

	// 速度计算: 入参 vel 是线速度 mm/s; 最大转速 rpm 由本式推导 (导程是唯一换算依据)
	const float vel_rpm = vel * 60.0f / daocheng ;
	const uint16_t vel_rpm_abs = (uint16_t)(fabsf(vel_rpm) + 0.5f);

	// 位置计算
	const float angle = 360.0f  * target / daocheng;
	float angle_abs = fabsf(angle);

	// 脉冲数计算
	const uint32_t clk = (uint32_t)(angle_abs / step_angle * xifen);
	(void)clk;  /* 保留：X_V2_Pos_Control 备用路径使用 */

	// 更新电机状态
	global_motor[idx].target_vel = vel_rpm;
	global_motor[idx].stepper_motor.target_vel = vel;
	global_motor[idx].target_pos = angle;
	global_motor[idx].stepper_motor.target_pos = target;
	// 测试用
	// float val = target;
	// int int_part = (int)val;
	// int frac_part = (int)((val - int_part) * 100 + 0.5);  // 保留两位小数，四舍五入
	// if (frac_part < 0) frac_part = -frac_part;  // 小数部分取绝对值
	// if (frac_part >= 100) {  // 处理进位，如 1.999 -> 2.00
	// 	int_part += 1;
	// 	frac_part -= 100;
	// }

	// char test[32];
	// int len = snprintf(test, sizeof(test), "%d.%02d", int_part, frac_part);
	// if (len > 0 && len < sizeof(test)) {
	// 	Usart_SendString(&huart1, (uint8_t*)test, len);
	// } else {
	// 	Usart_SendString(&huart1, (uint8_t*)"ERR_FMT\r\n", 9);
	// }
	// 直通限速位置模式
	// X_V2_Bypass_Pos_LV_Control(global_motor[idx].id, dir, vel_rpm_abs, angle_abs, 1, snf);
	// X_V2_Pos_Control(global_motor[idx].id, dir, vel_rpm_abs, 0, clk, 1, snf);
	// 加速度和减速度 (RPM/s)，根据实际系统调整
	uint16_t acc = 500;   // 加速斜率
	uint16_t dec = 500;   // 减速斜率

	// 使用梯形曲线加减速位置模式
	X_V2_Traj_Pos_Control(global_motor[idx].id, dir, acc, dec, vel_rpm_abs, angle_abs, 1, snf);

}

/**
 * @brief 速度模式驱动电机（用于外部位置环）
 * @param idx       电机索引
 * @param vel_rpm   目标速度 (RPM)，可为正或负，内部自动处理方向
 * @param acc_rpm_s 加速度 (RPM/s)
 */
void motor_run_velocity_mode(uint8_t idx, float vel_rpm, uint16_t acc_rpm_s) {
	uint8_t dir = (vel_rpm >= 0) ? 0 : 1;
	float abs_vel = fabsf(vel_rpm);
	// 使用限电流版本可选
	X_V2_Vel_Control(global_motor[idx].id, dir, acc_rpm_s, abs_vel, false);
	// 记录当前目标速度
	global_motor[idx].target_vel = vel_rpm;
}

/**
 * 多电机停止函数
 *
 */
void motor_stop_all()
{
	for(int i = 0; i < MOTOR_NUM; i++) {
		X_V2_Stop_Now(global_motor[i].id, false);
		global_motor[i].state = 0;
	}
}

/**
 * @brief 单电机控制函数（绝对位置控制）
 * @param idx : 电机索引号
 * @param direction ：电机旋转方向
 * @param distance ：步进电机移动距离 mm
 * @param vel ：步进电机位移速度 mm/s
 */
void motor_single_control(uint8_t idx, uint8_t direction, float distance, float vel)
{
	// 位置换算，0正1负
	float displacement = (direction == 0) ? distance : -distance;

	// 1. 检查所有限制条件 (使用默认速度)：解除限制 4.9
	//float default_speed = global_motor[idx].vel_max * 0.5f; // 使用50%最大速度
	//if (vel > default_speed) vel = default_speed;
	// float val = vel;
	// int int_part = (int)val;
	// int frac_part = (int)((val - int_part) * 100 + 0.5);  // 保留两位小数，四舍五入
	// if (frac_part < 0) frac_part = -frac_part;  // 小数部分取绝对值
	// if (frac_part >= 100) {  // 处理进位，如 1.999 -> 2.00
	// 	int_part += 1;
	// 	frac_part -= 100;
	// }
	//
	// char test[32];
	// int len = snprintf(test, sizeof(test), "%d.%02d", int_part, frac_part);
	// if (len > 0 && len < sizeof(test)) {
	// 	Usart_SendString(&huart1, (uint8_t*)test, len);
	// } else {
	// 	Usart_SendString(&huart1, (uint8_t*)"ERR_FMT\r\n", 9);
	// }

	// 调用底层控制函数
	motor_run(idx, vel, displacement, 0);
}

// 多电机同步控制函数
/**
 *
 * @param count :电机数量
 * @param start_idx ：电机初始索引值
 * @param distance ：电机移动距离数组
 */
void motor_sync_control(uint8_t count, uint8_t start_idx, float distance[])
{
	float max_distance = 0;
	uint16_t speed[MOTOR_NUM];

	// 边界裁剪：防止越界访问 global_motor[] / speed[] / distance[]
	if (start_idx >= MOTOR_NUM) return;
	if (count > (uint8_t)(MOTOR_NUM - start_idx)) {
		count = (uint8_t)(MOTOR_NUM - start_idx);
	}
	if (count == 0) return;

	// 求本批次的最大绝对位移，作为速度分配的基准
	for (uint8_t i = 0; i < count; i++)
	{
		max_distance = fmaxf(max_distance, fabsf(distance[i]));
	}

	// ==================== 速度分配 ====================
	// 动态速度调整：线性比例控制，考虑每个电机的最大速度限制
	for (int i = start_idx; i < start_idx + count; i++)
	{
		float abs_distance = fabsf(distance[i-start_idx]);
		float ratio = (max_distance > 0) ? (abs_distance / max_distance) : 0;

		// 步进电机速度分配计算
		/* vel_max 语义统一为「线速度 mm/s」; 最大转速 rpm 由 motor_run()
		 * 用 rpm = mm_per_s * 60 / 导程 推导 (导程变化时只需改导程, 不必再折算上限)。
		 * [2026-10-27] 原写法 vel_max/60*daocheng 把 vel_max 当成 rpm 用,
		 * 导程改成 1mm 后把上限压到 120/60*1 = 2 mm/s。 */
		float vel_max = (float)global_motor[i].vel_max;

		// 计算当前步进电机速度
		float calculated_speed = ratio * vel_max;
		speed[i] =  calculated_speed == 0? (uint16_t)vel_max: (uint16_t)calculated_speed;
		// 储存目标电机位移与速度
		global_motor[i].target_pos = distance[i-start_idx];
		global_motor[i].stepper_motor.target_vel = speed[i];
	}

	// ==================== 执行同步控制 ====================
	// 最后一个电机用于其他控制
	for (int i = start_idx; i < start_idx + count; i++)
	{
		motor_run(i, global_motor[i].stepper_motor.target_vel, global_motor[i].target_pos, true);

		// 等待当前电机的 3 帧全部发出，避免 burst 堵塞
		uint32_t wait = 50000; // ~1ms @480MHz
		while (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) < 3 && wait-- > 0) {
			for (volatile int d = 0; d < 48; d++); // ~100ns
		}
		if (wait == 0) {
			// CAN 堵塞 → 等待后重启恢复
			HAL_FDCAN_Stop(&hfdcan1);
			osDelay(20);  // 等待总线错误帧消散
			HAL_FDCAN_Start(&hfdcan1);
			// 重新激活中断通知
			HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
			HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_TX_COMPLETE, 0);
		}

		// 帧组间延迟：给总线时间发送当前电机的帧，再发下一个电机
		osDelay(2);  // 2ms，500kbps 下足够发完 3 帧（~0.7ms）
	}

	// 触发同步控制
	X_V2_Synchronous_motion(0);
	osDelay(10);
}

/**
 *
 * @param kinematic : 运动学函数，接入不同运动学模型
 * @param R : 半径 mm
 * @param theta : 弯曲角 rad
 * @param phi : 旋转角 rad
 * @param deltaL : 变化长度 mm
 */
void motor_kinematic_control (Kinematic kinematic, float R[], float theta[], float phi, float deltaL[])
{
	// ==================== 计算肌腱长度变化 ====================
	kinematic(R, theta, phi, deltaL);

	// ==================== 检查计算结果 ====================
	/* deltaL[] 只含臂体 6 路, 不能用 MOTOR_NUM 循环 (会越界读 7~12) */
	for (int i = 0; i < ARM_MOTOR_NUM; i++) {
		if (isnan(deltaL[i]) || isinf(deltaL[i])) {

			deltaL[i] = 0.0f; // 设为0防止错误传播
		}
	}

	// ==================== 执行同步控制 ====================
	/* 只同步**臂体 6 路**电机 (地址 1~6, 索引 0~5), 不能同步全部 12 路:
	 * 灵巧手 6 路 (7~12) 由 DHand 单独控制, 若一并同步会被臂体运动带偏。
	 * 注意第 2 个参数是 global_motor[] 的 0 基索引, 不是电机地址。 */
	motor_sync_control(ARM_MOTOR_NUM, 0, deltaL);
}

/**
 * @brief 将步进电机的角度信息转换为位移信息
 * @param motor_index: 电机索引
 * @param angle: 角度信息（单位：度）
 * @return 位移信息（单位：mm）
 */
float motor_angle_to_displacement(uint8_t motor_index, float angle)
{
    if (motor_index >= MOTOR_NUM) {
        return 0.0f;
    }

    StepperMotor *stepper = &global_motor[motor_index].stepper_motor;

    // 计算每转的步数
    float steps_per_rev = 360.0f / stepper->step_angle * stepper->xifen;

    // 计算角度对应的步数
    float steps = angle / 360.0f * steps_per_rev;

    // 计算位移：步数 * 导程 / 每转步数
    float displacement = steps * stepper -> daocheng / (360.0f / stepper->step_angle * stepper->xifen);

    // 更新电机结构体中的位置信息
    stepper -> current_pos = displacement;
    global_motor[motor_index].current_pos = angle * 180.0f / 3.1415926f; // 转换为弧度并存储

    return displacement;
}

/**
 * @brief 将位移信息转换为步进电机的角度信息
 * @param motor_index: 电机索引
 * @param displacement: 位移信息（单位：mm）
 * @return 角度信息（单位：度）
 */
float motor_displacement_to_angle(uint8_t motor_index, float displacement)
{
    if (motor_index >= MOTOR_NUM) {
        return 0.0f;
    }

    StepperMotor *stepper = &global_motor[motor_index].stepper_motor;

    // 计算每转的步数
    float steps_per_rev = 360.0f / stepper->step_angle * stepper->xifen;

    // 计算位移对应的步数
    float steps = displacement * steps_per_rev / stepper->daocheng;

    // 计算角度：步数 / 每转步数 * 360度
    float angle = steps / steps_per_rev * 360.0f;

    // 更新电机结构体中的位置信息
    stepper->current_pos = displacement;
    global_motor[motor_index].current_pos = angle * 180.0f / 3.1415926f; // 转换为弧度并存储

    return angle;
}

// ==================== 电机状态定期检查 ====================

/**
 * @brief 电机状态定期检查函数
 *
 * 应定期调用（如每100ms），检查电机状态和限制条件
 */
void motor_status_check(void)
{

    for (int i = 0; i < MOTOR_NUM; i++) {
    	X_V2_Read_Sys_Params(global_motor[i].id, S_CPOS);
    	osDelay(1); // 延时等待响应
    	X_V2_Read_Sys_Params(global_motor[i].id, S_VEL);
    	osDelay(1); // 延时等待响应
    	/* 0x3A 状态标志位 (bit0 = 使能状态) → 回调解入 global_motor[].state,
    	 * 供 motor_update_enable_state() 判断 robot.CR.state */
    	X_V2_Read_Sys_Params(global_motor[i].id, S_FLAG);
    	osDelay(1); // 延时等待响应
    }
}

/**
 * @brief 依据 6 路电机的「实际使能状态」刷新 robot.CR.state
 *
 * 判据: global_motor[0..5].state 全部为 true → robot.CR.state = 1;
 *       只要有任何一路未使能 → robot.CR.state = 0。
 *
 * state 的来源是电机的真实回复:
 *   - 0xF3 使能命令的回复 [F3][status][6B], status==0x02 视为使能成功;
 *   - 0x3A 状态标志位回复 (bit0 = 使能状态), 由 motor_status_check() 每 200ms 轮询刷新。
 *
 * 因此 robot.CR.state 只会在"电机真的使能"之后才置 1, 掉线/失能会立刻回到 0。
 */
void motor_update_enable_state(void)
{
	bool all_enabled = true;

	for (int i = 0; i < MOTOR_NUM; i++) {
		if (!global_motor[i].state) { all_enabled = false; break; }
	}
	robot_set_cr_state(all_enabled);
}

void motor_read_positions(void)
{
    for (int i = 0; i < MOTOR_NUM; i++) {
        X_V2_Read_Sys_Params(global_motor[i].id, S_CPOS);
        osDelay(1);   // 等响应回来 (由 CAN 回调解入 stepper_motor.current_pos)
    }
}

/* ==================== 电流 / 力矩 ==================== */

/** 电机索引 → 减速比 (1~6 号臂体, 7~12 号灵巧手) */
static float _motor_gear_ratio(uint8_t motor_idx)
{
    if (motor_idx >= MOTOR_NUM) return 1.0f;
    return (motor_idx < (uint8_t)ARM_MOTOR_NUM) ? MOTOR_GEAR_ARM : MOTOR_GEAR_HAND;
}

float motor_current_to_torque(uint8_t motor_idx, float current_ma)
{
    /* mA → A, 再乘本体转矩常数与减速比 (减速比放大输出力矩) */
    const float amps = current_ma / 1000.0f;
    return amps * MOTOR_KT_NM_PER_A * _motor_gear_ratio(motor_idx);
}

void motor_update_torque(void)
{
    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        global_motor[i].torque_nm =
            motor_current_to_torque(i, global_motor[i].phase_current_ma);
    }
}

float motor_get_torque(uint8_t motor_idx)
{
    if (motor_idx >= MOTOR_NUM) return 0.0f;
    return global_motor[motor_idx].torque_nm;
}

/**
 * @brief 读取指定电机区间的电流/位置 (闭环控制用)
 * @param first_idx 起始索引 (0 基)
 * @param count     路数
 */
void motor_read_current_pos(uint8_t first_idx, uint8_t count)
{
    if (count == 0u || first_idx >= MOTOR_NUM) return;
    if (count > (uint8_t)(MOTOR_NUM - first_idx)) count = (uint8_t)(MOTOR_NUM - first_idx);

    for (uint8_t i = 0; i < count; i++) {
        const uint8_t idx = (uint8_t)(first_idx + i);
        X_V2_Read_Sys_Params(global_motor[idx].id, S_CPHA);   /* 0x27 相电流 */
        osDelay(1);
        X_V2_Read_Sys_Params(global_motor[idx].id, S_CPOS);   /* 0x36 实时位置 */
        osDelay(1);
    }

    /* 电流读完后统一刷新力矩估计 */
    motor_update_torque();
}

uint8_t motor_reached_mask(const float pos0[ARM_MOTOR_NUM], float delta_mm,
                           float pos_tol, float vel_tol)
{
    uint8_t mask = 0;
    const float need = fabsf(delta_mm) - pos_tol;
    if (need <= 0.0f) return 0;      /* 指令位移小于容差, 无需等待 */

    /* 只检查臂体 6 路 (pos0 按 ARM_MOTOR_NUM 提供) */
    for (int i = 0; i < ARM_MOTOR_NUM; i++) {
        const float moved = fabsf(global_motor[i].stepper_motor.current_pos - pos0[i]);
        const float vel   = fabsf(global_motor[i].stepper_motor.current_vel);
        if (moved < need || vel > vel_tol) mask |= (uint8_t)(1u << i);
    }
    return mask;
}

bool motor_all_reached(const float pos0[ARM_MOTOR_NUM], float delta_mm,
                       float pos_tol, float vel_tol)
{
    return motor_reached_mask(pos0, delta_mm, pos_tol, vel_tol) == 0;
}

/* ---------------------------------------------------------------------------
 * 初始化: 同步旋转 (开机自检动作)
 *
 * 让电机 7~12 (灵巧手 6 路) 同步正转一整圈, 用于确认 CAN 通路与驱动均正常。
 *
 * 传动方式为**绕线轮直驱** (不用丝杠 daocheng), 换算全部经 Pulley:
 *     驱动丝位移 mm = 周长 × (deg / 360)      转一圈 = π×D ≈ 47.12mm
 *     线速度   mm/s = rpm × 周长 / 60
 *
 * 注意 target 仍是「mm 语义」: motor_run 内部按 丝杠导程 换算角度,
 * 故这里必须把「绕线轮位移」再折算成该 mm 值 —— 由 _pulley_target_mm() 完成。
 *
 * 为什么要逐路 motor_run():
 *   motor_sync_control() 会把每路速度截断成 uint16_t 整数 mm/s,
 *   低速场合会被截成 0 导致电机不转。
 *   这里直接下发浮点线速度, 并以 snf=1 标记同步触发, 让六路同时启动。
 * ------------------------------------------------------------------------- */
#define MOTOR_INIT_ROT_FIRST_ID   7      /* 起始电机号 */
#define MOTOR_INIT_ROT_COUNT      6      /* 7,8,9,10,11,12 共 6 路 */

/* 绕线轮量 → motor_run 的 target / vel (丝杠 mm 语义)
 *
 * motor_run 内部统一按 丝杠导程 换算:
 *     angle = 360 × target / daocheng
 *     rpm   = vel × 60 / daocheng
 * 绕线轮机构的真实几何是:
 *     angle = 360 × s / 周长        (s = 丝位移)
 * 两者联立, 丝位移 s 需要先折成 target, 转速也要折成 vel, 且用同一个系数:
 *     target = s   × daocheng / 周长
 *     vel    = rpm × 周长 / 60 × daocheng / 周长 = rpm × daocheng / 60
 * ⇒ 折算系数 k = daocheng / 周长, 位移与速度都必须乘 k (只折算位移会导致转速放大)。 */
static float _pulley_ratio(const GlobalMotor *m)
{
    const float circ = Pulley_Circumference(&m->pulley);
    const float dao  = (float)m->stepper_motor.daocheng;
    if (circ <= 0.0f || dao <= 0.0f) return 0.0f;
    return dao / circ;
}

void motor_init_sync_rotate(float deg, float rpm)
{
    if (MOTOR_INIT_ROT_FIRST_ID < 1u) return;
    if (deg == 0.0f) return;

    const uint8_t start_idx = (uint8_t)(MOTOR_INIT_ROT_FIRST_ID - 1u);  /* 7 → 索引 6 */
    if (start_idx >= MOTOR_NUM) return;

    uint8_t count = MOTOR_INIT_ROT_COUNT;
    if (count > (uint8_t)(MOTOR_NUM - start_idx)) {
        count = (uint8_t)(MOTOR_NUM - start_idx);     /* 防止越界 */
    }
    if (count == 0u) return;

    for (uint8_t i = 0; i < count; i++) {
        const uint8_t idx = (uint8_t)(start_idx + i);
        const GlobalMotor *m = &global_motor[idx];
        const float k = _pulley_ratio(m);
        if (k <= 0.0f) continue;

        /* 绕线轮几何 → 丝位移 / 丝线速度, 再乘同一系数 k 折成 motor_run 语义 */
        const float strand_mm = Pulley_Circumference(&m->pulley) * (deg / 360.0f);
        const float strand_v  = fabsf(Pulley_RpmToMmPerSec(&m->pulley, rpm));

        /* snf=1: 同步触发, 六路在同一时刻启动 */
        motor_run((int)idx, strand_v * k, strand_mm * k, 1);

        /* 帧组间延迟: 500kbps 下~0.7ms 发完 3 帧, 留余量避免 FIFO 堵塞 */
        osDelay(2);
    }
}

/* ---------------------------------------------------------------------------
 * 六电机整体执行 (臂体 / 灵巧手两条独立通路)
 *
 * 两组电机物理独立、控制链路互不依赖, 因此**分开下发**:
 *   - 单次阻塞时长 = 路数 × ~2ms, 合并成 12 路并不更快;
 *   - 分开可避免 12 路连发触发 FIFO 拥塞后的 Stop/Start 恢复 (会停 CAN 20ms);
 *   - 某组故障不影响另一组动作。
 *
 * 入参位移单位均为 mm, 带符号; 组内按 vel_max 比例分配速度, snf=1 同步触发。
 * ------------------------------------------------------------------------- */

/* 臂体: 电机 1~6, 对应全局索引 0~5 */
void motor_exec_arm(const float dist_mm[ARM_MOTOR_NUM])
{
    if (dist_mm == NULL) return;

    /* motor_sync_control 内部会以 distance[] 的绝对最大值分配速度, 且按其
     * 0基索引取 global_motor[], 这里索引 0 即电机 1 */
    motor_sync_control(ARM_MOTOR_NUM, 0, (float *)dist_mm);
}

/* 灵巧手: 电机 7~12, 对应全局索引 6~11 */
void motor_exec_hand(const float dist_mm[HAND_MOTOR_NUM])
{
    if (dist_mm == NULL) return;

    const uint8_t start_idx = (uint8_t)(MOTOR_HAND_FIRST_ID - 1u);   /* 7 → 6 */
    if (start_idx >= MOTOR_NUM) return;

    uint8_t count = HAND_MOTOR_NUM;
    if (count > (uint8_t)(MOTOR_NUM - start_idx)) {
        count = (uint8_t)(MOTOR_NUM - start_idx);    /* 防止越界 */
    }
    if (count == 0u) return;

    motor_sync_control(count, start_idx, (float *)dist_mm);
}

