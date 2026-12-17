//
// Created by blin on 2026/3/7.
//

#ifndef CONTROLSYSTEM_MOTOR_H
#define CONTROLSYSTEM_MOTOR_H
#include "stdint.h"

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>   /* NULL (Pulley_* 内联函数使用) */
/**********************************************************
***	编写作者：Lin

***	qq：1071378062
**********************************************************/

#define MOTOR_NUM 12 // 定义电机数量 (1~12 号, 含灵巧手 6 路)
#define MOTOR_ID 1// 定义电机起始 ID

/* 臂体电机数量 (地址 1~6, 索引 0~5)。灵巧手为 7~12。
 * 运动学 / 标定等只用臂体的场合必须用本宏, 不能用 MOTOR_NUM。 */
#define ARM_MOTOR_NUM 6

/* 灵巧手电机 (地址 7~12, 索引 6~11) */
#define MOTOR_HAND_FIRST_ID 7
#define HAND_MOTOR_NUM      6

// ==================== Emm_V5 步进闭环：反馈指令帧结构体 ====================
// 帧格式以 `0x6B` 结尾（文档称“校验字节”，发送端固定为 0x6B）
// 常见 ACK：addr + func + status + 0x6B
// status：0x02=正确，0xEE=错误（按你提供的表）

typedef enum {
	EMM_STATUS_OK  = 0x02,
	EMM_STATUS_ERR = 0xEE,
} Emm_Status_t;

typedef struct {
	uint8_t addr;   // 地址
	uint8_t func;   // 功能码
	uint8_t status; // 02:正确, EE:错误
	uint8_t check;  // 固定 0x6B
} Emm_AckFrame_t;

// 读取电机目标位置（功能码 0x33）
// 正常返回：addr + 0x33 + sign + pos(4字节, 大端) + 0x6B
// 错误返回：addr + 0x33 + 0xEE + 0x6B
typedef struct {
	uint8_t addr;      // 地址
	uint8_t func;      // 0x33
	uint8_t sign;      // 符号字节（表格里写“符号(01)”）
	uint8_t pos_be[4]; // 目标位置，4字节大端
	uint8_t check;     // 固定 0x6B
} Emm_posFrame_t;

typedef union {
	Emm_AckFrame_t  ack;
	Emm_posFrame_t tpos;
	uint8_t raw[16]; // 兜底：保留原始字节
} Emm_FeedbackFrame_t;

// 4字节大端转 int32（避免依赖编译器对 inline/C99 的支持）
#define EMMV5_POS_BE_TO_I32(pos_be) \
((int32_t)( \
((uint32_t)((pos_be)[0]) << 24) | \
((uint32_t)((pos_be)[1]) << 16) | \
((uint32_t)((pos_be)[2]) << 8)  | \
((uint32_t)((pos_be)[3]) << 0)  \
))

// ==================== 电机外设反馈数据结构体 ====================
typedef struct MotorFeedback {
    uint8_t addr;          // 电机地址
    uint8_t func;          // 功能码
	uint8_t total_byte;
	uint8_t configure;
	uint8_t vol; //电压
	uint16_t current; //电流
	uint16_t encoding; //磁编码器值
	uint8_t motor_data_target[3];
    int16_t motor_data_cur[3];   // pos, vel, acc 数据 (单位: 0.01mm, 0.01mm/s, 0.01mm/s^2),目前电机反馈只有位置和速度，无法实现加速度
    uint8_t state;         // 电机状态 (02: 运行, E2:无响应 ,EE: 异常)，判断时出问题直接判断EE即可
} MotorFeedback;

// ==================== 步进电机参数 ====================

typedef struct
{
	uint8_t daocheng;
	uint16_t xifen;
	float step_angle;
	float current_pos; // mm
	float target_pos; // mm
	float current_vel; // mm/s
	float target_vel; // mm/s
	float current_acc; //mm/s^2
} StepperMotor;

typedef struct ServoMotor
{
	uint8_t daocheng;
	uint8_t xifen;
	float step_angle;
	float current_pos; // mm
	float target_pos; // mm
	float current_vel; // mm/s
	float target_vel; // mm/s
} ServoMotor;

/* ==================== 绕线轮 (传动机构) ====================
 * 电机轴直接驱动绕线轮, 轮转一圈 → 驱动丝位移 = 周长 π×D。
 *
 * 与 StepperMotor.daocheng 的区别:
 *   daocheng      : uint8_t, 丝杠机构的导程 (mm/圈), 供丝杠电机使用
 *   Pulley.diameter: float,  绕线轮直径 (mm), 供绕线轮机构使用
 * 二者是**互斥的两种传动方式**, 不要混用:
 *   - 走丝杠时看 daocheng;
 *   - 走绕线轮时看 Pulley, 转一圈的丝位移由 PI × diameter 得到。
 * ----------------------------------------------------------------- */
typedef struct
{
	float diameter;   // 绕线轮直径 D (mm)
} Pulley;

#define PULLEY_PI   3.14159265358979f

/** 绕线轮周长 = 轮转一圈的驱动丝位移 (mm) */
static inline float Pulley_Circumference(const Pulley *p)
{
	return (p == NULL) ? 0.0f : (PULLEY_PI * p->diameter);
}

/** 驱动丝位移 (mm) → 电机转角 (deg) : θ = s / r × 180/π = 2s / D × 180/π */
static inline float Pulley_MmToAngle(const Pulley *p, float mm)
{
	return (p == NULL || p->diameter <= 0.0f)
	          ? 0.0f
	          : (mm / (p->diameter * 0.5f)) * (180.0f / PULLEY_PI);
}

/** 电机转角 (deg) → 驱动丝位移 (mm) */
static inline float Pulley_AngleToMm(const Pulley *p, float deg)
{
	return (p == NULL || p->diameter <= 0.0f)
	          ? 0.0f
	          : (deg * (PULLEY_PI / 180.0f)) * (p->diameter * 0.5f);
}

/** 转速 (rpm) → 驱动丝线速度 (mm/s) */
static inline float Pulley_RpmToMmPerSec(const Pulley *p, float rpm)
{
	return Pulley_Circumference(p) * rpm / 60.0f;
}

// ==================== 全局电机结构体 ====================
typedef struct GlobalMotor
{
	int id;
	bool state;
	StepperMotor stepper_motor;
	ServoMotor servo_motor;
	Pulley pulley;      /* 该电机轴的绕线轮 (直驱机构) */
	uint8_t last_response_time;
	uint8_t timeout_threshold;
	float current_pos; // deg (由 0x36 实时位置/0x33 目标位置回复写入)
	float current_vel; // rpm
	float current_acc; // rad/s^2
	float phase_current_ma;  /* 相电流反馈 (mA), 由 0x27 回复写入 */
	float torque_nm;         /* 估计力矩 (N·m), 由 phase_current_ma 换算 */
	float target_pos;
	float target_vel;
	float target_acc;
	float vel_max;
	uint8_t size;
	uint8_t cmd[32];
} GlobalMotor;

void motor_init();
void motor_run(int idx, float vel, float target, uint8_t snf);
void motor_enable(uint8_t addr, bool enable);
void motor_stop_all();
void motor_single_control(uint8_t idx, uint8_t direction, float distance, float vel);
void motor_sync_control(uint8_t count, uint8_t start_idx, float distance[]);

/**
 * @brief 臂体六电机整体执行 (电机 1~6, 索引 0~5)
 * @param dist_mm 各电机目标位移 (mm, 带符号), 长度 ARM_MOTOR_NUM
 * @note  组内按 vel_max 比例分配速度, snf=1 同步触发。
 */
void motor_exec_arm(const float dist_mm[ARM_MOTOR_NUM]);

/**
 * @brief 灵巧手六电机整体执行 (电机 7~12, 索引 6~11)
 * @param dist_mm 各电机目标位移 (mm, 带符号), 长度 HAND_MOTOR_NUM
 *                顺序: 电机 7,8,9,10,11,12
 * @note  组内按 vel_max 比例分配速度, snf=1 同步触发。
 */
void motor_exec_hand(const float dist_mm[HAND_MOTOR_NUM]);
typedef void (*Kinematic)(float R[], float theta[], float phi, float deltaL[]);
void motor_kinematic_control(Kinematic kinematic, float R[], float theta[], float phi, float deltaL[]);

// 新增函数 - 添加于2026-03-27 by Psyduck
void motor_status_check(void);

/**
 * @brief 依据 6 路电机的实际使能状态刷新 CR.state
 *
 * 全部电机 state==true → CR.state = 1; 有任何一路未使能 → CR.state = 0。
 * state 来自电机真实回复(0xF3 回复 status==0x02 / 0x3A 状态标志位 bit0),
 * 所以 CR.state 只会在「电机真的使能」之后才置 1。
 */
void motor_update_enable_state(void);

/**
 * @brief 读取 6 路电机实时位置 (仅位置, 比 motor_status_check 轻)
 * @note  阻塞 ~6ms (每路 osDelay(1) 等响应); 响应由 CAN 回调解入
 *        global_motor[].stepper_motor.current_pos (mm)
 */
void motor_read_positions(void);

/**
 * @brief 检查 6 路电机是否都已完成指令位移并停下
 *
 * 用于标定等「必须确认到位才能继续」的场合。
 * 判据 (6 路全部满足):
 *   ① |current_pos - pos0| >= |delta_mm| - pos_tol   (位移量到位)
 *   ② |current_vel|        <= vel_tol                (已停稳)
 *
 * @param pos0     指令下发时刻的位置基准 (mm, [MOTOR_NUM])
 * @param delta_mm 指令位移 (mm, 带符号)
 * @param pos_tol  到位容差 (mm)
 * @param vel_tol  判定停止的速度上限 (mm/s)
 * @return true = 6 路全部到位
 */
bool motor_all_reached(const float pos0[ARM_MOTOR_NUM], float delta_mm,
                       float pos_tol, float vel_tol);

/**
 * @brief 返回「未到位」电机位掩码 (bit i = 电机 i 未到位)
 * @return 0 表示全部到位
 */
uint8_t motor_reached_mask(const float pos0[ARM_MOTOR_NUM], float delta_mm,
                           float pos_tol, float vel_tol);

float motor_angle_to_displacement(uint8_t motor_index, float angle);
float motor_displacement_to_angle(uint8_t motor_index, float displacement);

/**
 * @brief 初始化自检: 电机 7~12 同步旋转指定角度
 *
 * 用于开机确认 CAN 通路与驱动在线。
 *   - 本机构为绕线轮直驱, daocheng = 绕线轮周长 (π×15 ≈ 47.12mm):
 *       displacement(mm)  = 周长 × deg / 360      (转一圈 = 47.12mm)
 *       speed(mm/s)       = rpm × 周长 / 60
 *   - 走 motor_run() 逐路下发(保持浮点速度), 不用 motor_sync_control(),
 *     因为后者会把速度截断成整数 mm/s, 低速会被截成 0 导致电机不转。
 *
 * @param deg 旋转角度 (度), 360 表示一整圈
 * @param rpm 电机转速 (转/分)
 * @note  内部含 osDelay 帧间延时, 须在调度器启动后调用。
 */
void motor_init_sync_rotate(float deg, float rpm);

/* ==================== 力矩估计 ====================
 *
 * 电机型号: JGB37-520 直流减速电机
 *   1~6 号  : 减速比 168 / 270 (臂体)
 *   7~12 号 : 减速比 18.8       (灵巧手)
 *
 * 力矩 = 相电流 × Kt × 减速比
 *   Kt 为电机本体转矩常数 (N·m/A), 手册未给出, 先给可标定占位值。
 *   实际使用时按实测校准: 让电机输出已知力矩, 反算 Kt。
 *
 * 相电流单位: mA (手册 Ma_Limit 范围 200~3000mA)
 * 力矩单位  : N·m
 * ------------------------------------------------------------------------- */

/* ---------------------------------------------------------------
 * 转矩常数 Kt (N·m/A)
 *
 * 来源: JGB37-520-1260 (12V) 公开规格表, 由 11 个减速比下的
 *       额定/堵转扭矩反推电机本体扭矩, 各档结果高度一致:
 *         本体额定 ≈ 0.0223 Kg·cm = 0.00219 N·m
 *         本体堵转 ≈ 0.0901 Kg·cm = 0.00884 N·m
 *
 * 520 有刷电机堵转电流约 3.0A (与驱动器 Ma_Limit 上限 3000mA 吻合):
 *         Kt = 0.00884 / 3.0 ≈ 0.00295 N·m/A
 *
 * 另一路校验: 额定点 0.6A 反推得到 0.0036, 与上式同量级。
 * 取 0.0030 N·m/A 作为工程值。若实测偏差较大, 直接改本宏即可。
 * --------------------------------------------------------------- */
#ifndef MOTOR_KT_NM_PER_A
#define MOTOR_KT_NM_PER_A      0.0030f   /* JGB37-520 本体转矩常数 (N·m/A) */
#endif

#ifndef MOTOR_GEAR_ARM          /* 臂体 1~6 号 */
#define MOTOR_GEAR_ARM         168.0f
#endif
#ifndef MOTOR_GEAR_HAND         /* 灵巧手 7~12 号 */
#define MOTOR_GEAR_HAND        18.8f
#endif

/**
 * @brief 电流 (mA) → 力矩 (N·m)
 * @param motor_idx 电机索引, 用来取该电机的减速比
 * @param current_ma 相电流 (mA)
 * @return 估计力矩 (N·m)
 */
float motor_current_to_torque(uint8_t motor_idx, float current_ma);

/**
 * @brief 刷新全部电机的力矩估计 (电流 → 力矩)
 *
 * 闭环控制与状态帧上报都会用到, 在读取电流之后调用一次即可。
 */
void motor_update_torque(void);

/**
 * @brief 读取指定电机的力矩 (N·m)
 */
float motor_get_torque(uint8_t motor_idx);

/**
 * @brief 读取指定电机区间的相电流与位置 (闭环控制用)
 * @param first_idx 起始索引 (0 基)
 * @param count     路数
 * @note  读完自动刷新力矩估计 motor_update_torque()
 */
void motor_read_current_pos(uint8_t first_idx, uint8_t count);

extern GlobalMotor global_motor[MOTOR_NUM];
extern MotorFeedback motor_feedback[MOTOR_NUM];
#endif //CONTROLSYSTEM_MOTOR_H