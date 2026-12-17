/**
 * X_V2 步进闭环驱动 — 电机控制库
 *
 * Motor 结构体 + 指令构建 + 指令解析
 *
 * 功能码只保留**驱动层 (X_V2.c) 实际发送**的那些:
 *   - 每个功能码都能在 X_V2.c 中找到对应的 cmd[] = 0xNN 或 SysParams_t 分派;
 *   - X_V2.c 中既不存在、也没有任何发送路径的编号已删除, 不再预留。
 * 需要新增指令时, 先确认 X_V2.c 有对应发送函数, 再在此登记功能码。
 */

#ifndef MOTOR_CMD_PARSER_H
#define MOTOR_CMD_PARSER_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "Motor/Motor.h"
#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  X_V2 功能码 (仅保留驱动层实际使用项)
 * ================================================================ */

/* --- 运动控制 --- */
#define X_V2_FC_MOTOR_ENABLE       0xF3   /* 电机使能 / 失能 */
#define X_V2_FC_SPEED_MODE         0xF6   /* 速度模式 */
#define X_V2_FC_POSITION_MODE      0xFD   /* 位置模式 */
#define X_V2_FC_IMMEDIATE_STOP     0xFE   /* 立即停止 */
#define X_V2_FC_SYNC_MOTION        0xFF   /* 同步触发运动 */

/* --- 回零 / 标定 --- */
#define X_V2_FC_SET_HOME           0x93   /* 设置零点 */
#define X_V2_FC_TRIGGER_HOMING     0x9A   /* 触发回零 */
#define X_V2_FC_ABORT_HOMING       0x9C   /* 中止回零 */
#define X_V2_FC_READ_HOMING_PARAM  0x22   /* 读回零参数 */
#define X_V2_FC_WRITE_HOMING_PARAM 0x4C   /* 写回零参数 */
#define X_V2_FC_READ_HOMING_STATUS 0x3B   /* 读回零状态 */

/* --- 系统维护 --- */
#define X_V2_FC_TRIGGER_CALIB      0x06   /* 触发标定 */
#define X_V2_FC_CLEAR_POSITION     0x0A   /* 清除位置 */
#define X_V2_FC_RELEASE_STALL      0x0E   /* 解除堵转 */
#define X_V2_FC_FACTORY_RESET      0x0F   /* 恢复出厂 */

/* --- 参数读取 --- */
#define X_V2_FC_READ_POS_PID       0x21   /* 读位置环 PID */
#define X_V2_FC_READ_BUS_VOLTAGE   0x24   /* 读总线电压  (S_VBUS) */
#define X_V2_FC_READ_PHASE_CURRENT 0x27   /* 读相电流    (S_CPHA) */
#define X_V2_FC_READ_ENCODER       0x31   /* 读编码器值  (S_ENCL) */
#define X_V2_FC_READ_INPUT_PULSES  0x32   /* 读输入脉冲数(S_CLKI) */
#define X_V2_FC_READ_TARGET_POS    0x33   /* 读目标位置  (S_TPOS) */
#define X_V2_FC_READ_REALTIME_TPOS 0x34   /* 读实时目标位置 (S_SPOS) */
#define X_V2_FC_READ_REALTIME_SPD  0x35   /* 读实时转速  (S_VEL)  */
#define X_V2_FC_READ_REALTIME_POS  0x36   /* 读实时位置  (S_CPOS) */
#define X_V2_FC_READ_POS_ERROR     0x37   /* 读位置误差  (S_PERR) */
#define X_V2_FC_READ_MOTOR_STATUS  0x3A   /* 读状态标志位(S_FLAG) */
#define X_V2_FC_READ_DRV_CONFIG    0x42   /* 读驱动配置 */
#define X_V2_FC_READ_SYS_STATUS    0x43   /* 读系统状态 */

/* --- 参数写入 --- */
#define X_V2_FC_WRITE_MICROSTEP    0x84   /* 写细分 */
#define X_V2_FC_WRITE_ID_ADDR      0xAE   /* 写设备地址 */
#define X_V2_FC_WRITE_LOOP_MODE    0x46   /* 写闭环模式 */
#define X_V2_FC_WRITE_OPEN_CURRENT 0x44   /* 写开环电流 */
#define X_V2_FC_WRITE_POS_PID      0x4A   /* 写位置环 PID */
#define X_V2_FC_WRITE_VEL_SCALE    0x4F   /* 写速度比例系数 */

#define X_V2_DIR_CW    0x00
#define X_V2_DIR_CCW   0x01
#define X_V2_POS_REL   0x00
#define X_V2_POS_ABS   0x01

#define X_V2_ST_OK          0x02
#define X_V2_ST_COND_FAIL   0xE2
#define X_V2_ST_ERROR       0xEE
#define X_V2_ST_REACHED     0x9F

/* ================================================================
 *  返回值
 * ================================================================ */
extern volatile uint32_t arps_rx_tick[MOTOR_NUM];  /* 每路最近一次有效反馈时间 (ms) */

typedef enum {
    X_V2_OK             =  0,
    X_V2_ERR_TOO_SHORT  = -1,
    X_V2_ERR_UNKNOWN_FC = -2,
    X_V2_ERR_CHECKSUM   = -3,
    X_V2_ERR_LENGTH     = -4,
	X_V2_ERR_ADDR		 = -5
} X_V2_result_t;


/* ================================================================
 *  工具
 * ================================================================ */
static inline uint16_t X_V2_be16(const uint8_t *p) {
    return ((uint16_t)p[0] << 8) | p[1];
}
static inline uint32_t X_V2_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

X_V2_result_t X_V2_parse_can(GlobalMotor *m, uint32_t can_ext_id,const uint8_t *buf, uint32_t len, bool verify_cs);
X_V2_result_t X_V2_build(GlobalMotor *m, uint8_t fc);

#ifdef __cplusplus
}
#endif
#endif /* MOTOR_CMD_PARSER_H */
