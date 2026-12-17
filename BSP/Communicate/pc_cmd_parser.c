/**
 * @file pc_cmd_parser.c
 * @brief 上位机指令解析库
 *
 * 负责解析上位机发送的指令，更新全局结构体，并分发给下位机
 *
 * @date 2026-03-30
 * @author blin
 */
#include "pc_cmd_parser.h"
#include "Motor/Motor.h"
#include "Sensor/Sensor.h"
#include "Robot/Robot.h"
#include "CR/SDM.h"
#include "CR/Perception.h"
#include "Relay/relay.h"   /* 电磁继电器控制 */
#include "Control/closed_loop.h"
#include "Control/linkage.h"
#include "Control/arps_port.h"
#include "proto.h"
#include "usart.h"
#include "cmsis_os2.h"
#include "string.h"
#include <stdio.h>

#include "cmd_packer.h"



/* 帧头 / 功能码 / 帧布局全部由 proto.h 统一定义 (单一来源) */

/* 帧解析状态机 */
typedef enum {
 CMD_STATE_HEAD = 0,   /* 等待帧头 PROTO_DOWNLINK_MAGIC */
 CMD_STATE_FUNC,       /* 已收到帧头，等待功能码 */
 CMD_STATE_LEN,        /* 已收到功能码，等待数据长度 L */
 CMD_STATE_DATA,       /* 已知 L，接收 L 字节数据 */
 CMD_STATE_CHECK       /* 等待校验和字节 */
} CmdParseState_t;

/* 解析缓冲区与状态 */
#define CTRL_BUF_SIZE  PROTO_DL_BUF_SIZE
static uint8_t s_ctrlBuf[CTRL_BUF_SIZE];
static uint8_t s_ctrlLen;
static uint16_t s_ctrlIdx; // 提升为 16 位以确保安全
static CmdParseState_t s_ctrlState = CMD_STATE_HEAD;

/* 连接状态 */
extern bool is_connected;

/**
 * @brief 重置控制指令解析状态
 */
static void pc_cmd_parser_reset(void) {
    s_ctrlState = CMD_STATE_HEAD;
    s_ctrlLen = 0;
    s_ctrlIdx = 0;
    // 增加：清理缓冲区
    memset(s_ctrlBuf, 0, CTRL_BUF_SIZE);
}

/* ==================== 公共处理器 (新旧功能码共用) ==================== */

static void _h_motor_disable(void)
{
    for (int i = 0; i < MOTOR_NUM; i++) {
        motor_enable(global_motor[i].id, false);
        global_motor[i].state = false;   /* 悲观置位: 等 0x3A 轮询确认再变化 */
        osDelay(1);
    }
    robot_set_cr_state(false);
}

static void _h_motor_enable(void)
{
    for (int i = 0; i < MOTOR_NUM; i++) {
        motor_enable(global_motor[i].id, true);
        osDelay(1);
    }
    /* 注意: 这里**不再**无条件 robot.CR.state = 1。
     * 置 1 的条件是「6 路电机都回复了已使能」——由 CAN 回调解入
     * global_motor[].state (0xF3 回复 status==0x02 或 0x3A 状态标志位 bit0),
     * 再由 motor_update_enable_state() 汇总:
     *   全部使能 → robot.CR.state = 1; 有任何一路未使能 → robot.CR.state = 0。
     * 该判定同时挂在 200ms 周期的 motor_status_check() 之后持续刷新。 */
    motor_update_enable_state();
}

/**
 * @brief 单电机定位: addr(1) dir(1) dist(2) vel(2) —— 数据段 6 字节
 *
 * 修 bug: 旧实现判断条件写成 `>= 8`, 注释写 `1+2+2+2`, 实际只读 6 字节。
 *         三处不一致 ⇒ 上位机按 6 字节发送时指令被静默丢弃。现统一为 `>= 6`。
 */
static void _h_motor_single(const uint8_t *d, uint8_t len)
{
    if (len < 6) return;

    const uint8_t  addr = d[0];
    const uint8_t  dir  = d[1];
    const uint16_t dist = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    const uint16_t vel  = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);

    if (addr < 1u || addr > MOTOR_NUM) return;
    motor_single_control((uint8_t)(addr - 1u), dir,
                         (float)dist / 100.0f, (float)vel / 100.0f);
}

/** @brief 多电机同步(连续): count(1) start_addr(1) count×int16(×0.01mm,带符号) */
static void _h_motor_sync(const uint8_t *d, uint8_t len)
{
    if (len < 2) return;

    uint8_t       count      = d[0];
    const uint8_t start_addr = d[1];

    if ((uint16_t)len < (uint16_t)(2u + (uint16_t)count * 2u)) return;

    const uint8_t start_idx = (start_addr > 0u) ? (uint8_t)(start_addr - 1u) : 0u;
    if (start_idx >= MOTOR_NUM) return;

    if (count > (uint8_t)(MOTOR_NUM - start_idx)) {
        count = (uint8_t)(MOTOR_NUM - start_idx);
    }
    if (count == 0u) return;

    float distances[MOTOR_NUM] = {0};
    for (uint8_t i = 0u; i < count; i++) {
        const int16_t raw = (int16_t)(((uint16_t)d[2 + i * 2] << 8)
                                    |  (uint16_t)d[3 + i * 2]);
        distances[i] = (float)raw / 100.0f;
    }
    motor_sync_control(count, start_idx, distances);
}

/** @brief 多电机自定义: count(1) + count×[addr(1) dir(1) dist(2)×0.01mm] */
static void _h_motor_custom(const uint8_t *d, uint8_t len)
{
    if (len < 1) return;

    const uint8_t count = d[0];
    if (count == 0u || count > MOTOR_NUM) return;
    if ((uint16_t)len < (uint16_t)(1u + (uint16_t)count * 4u)) return;

    for (uint8_t i = 0u; i < count; i++) {
        const uint8_t  addr = d[1 + i * 4];
        const uint8_t  dir  = d[2 + i * 4];
        const uint16_t dist = (uint16_t)(((uint16_t)d[3 + i * 4] << 8) | d[4 + i * 4]);

        if (addr < 1u || addr > MOTOR_NUM) continue;
        motor_single_control((uint8_t)(addr - 1u), dir,
                             (float)dist / 100.0f, 10.0f);   /* 默认 10 mm/s */
    }
}

/**
 * @brief 六电机整体执行 (臂体 1~6 / 灵巧手 7~12 共用解析)
 *
 * 数据段: count(1) + count × [dir(1) dist(2)]
 *   dir  : 0x00 = 正转, 0x01 = 反转 (其他值按 0x01 处理, 保守)
 *   dist : uint16 绝对值 ×100 mm, 恒为正 (不使用补码负数)
 *
 * 解析后按方向合成带符号位移交给 Motor 层: dir==0 → +dist, dir!=0 → -dist。
 *
 * 双重保护:
 *   1) 方向与幅值分离 —— 符号误判不会把 -10mm 读成 +645mm;
 *   2) 幅值上限 PROTO_EXEC_MAX_MM (50mm) —— 单次指令超过该值直接拒绝整帧,
 *      防止误填大数(如 0xFC18 = 645.36mm)导致电机大角度飞转。
 *
 * @param d        数据段
 * @param len      数据段长度
 * @param expect   期望路数 (ARM_MOTOR_NUM 或 HAND_MOTOR_NUM)
 * @param out      输出位移数组 (带符号), 长度 expect
 * @return true = 数据合法
 */
#define PROTO_EXEC_MAX_MM   50.0f    /* 单路位移上限 (mm), 超过则整帧拒绝 */

static bool _parse_six_motor(const uint8_t *d, uint8_t len,
                             uint8_t expect, float out[])
{
    if (d == NULL || out == NULL || len < 1u) return false;

    uint8_t count = d[0];
    if (count > expect) count = expect;                     /* 多余通道忽略 */
    /* 每组 3 字节: dir(1) + dist(2) */
    if ((uint16_t)len < (uint16_t)(1u + (uint16_t)count * 3u)) return false;

    for (uint8_t i = 0u; i < expect; i++) {
        if (i < count) {
            const uint8_t  dir = d[1 + i * 3];
            const uint16_t raw = (uint16_t)(((uint16_t)d[2 + i * 3] << 8) |
                                             (uint16_t)d[3 + i * 3]);
            const float dist = (float)raw / 100.0f;

            /* 幅度保护: 任一路超限则整帧拒绝, 避免半帧执行 */
            if (dist > PROTO_EXEC_MAX_MM) return false;

            /* 方向字节只认 0x00 为正, 其余一律按反转处理, 避免误判 */
            out[i] = (dir == 0x00u) ? dist : -dist;
        } else {
            out[i] = 0.0f;                                   /* 缺省补 0 */
        }
    }
    return true;
}

/** @brief 臂体六电机整体执行: 0x14 */
static void _h_arm_exec(const uint8_t *d, uint8_t len)
{
    float dist[ARM_MOTOR_NUM];

    if (!_parse_six_motor(d, len, ARM_MOTOR_NUM, dist)) return;
    motor_exec_arm(dist);
}

/** @brief 灵巧手六电机整体执行: 0xAA/0x2C */
static void _h_hand_exec(const uint8_t *d, uint8_t len)
{
    float dist[HAND_MOTOR_NUM];

    if (!_parse_six_motor(d, len, HAND_MOTOR_NUM, dist)) return;
    motor_exec_hand(dist);
}

/** @brief 电磁继电器单路: ch(1) state(1) */
static void _h_relay_set(const uint8_t *d, uint8_t len)
{
    if (len < 2u) return;
    if (d[0] >= (uint8_t)RELAY_NUM) return;      /* ch: 0=PE4, 1=PE5 */
    (void)Relay_Set((RelayChannel_t)d[0], d[1] != 0u);
}

/** @brief 电磁继电器双路: state1(1) state2(1) */
static void _h_relay_set_both(const uint8_t *d, uint8_t len)
{
    if (len < 2u) return;
    Relay_SetBoth(d[0] != 0u, d[1] != 0u);
}

/**
 * @brief 联动控制: relay_ch(1) count(1) + count×[addr(1) dir(1) dist(2)]
 *
 * 固件流程: 继电器断电 → 电机运动 → 到位后继电器自动上电 (见 Linkage_Tick)。
 */
static void _h_linkage(const uint8_t *d, uint8_t len)
{
    if (len < 2u) return;

    const uint8_t relay_ch = d[0];
    const uint8_t count    = d[1];
    if (count == 0u || count > MOTOR_NUM) return;
    if ((uint16_t)len < (uint16_t)(2u + (uint16_t)count * 4u)) return;

    float dist[MOTOR_NUM] = {0};
    uint8_t first = 0xFF;

    for (uint8_t i = 0u; i < count; i++) {
        const uint8_t  addr = d[2 + i * 4];
        const uint8_t  dir  = d[3 + i * 4];
        const uint16_t raw  = (uint16_t)(((uint16_t)d[4 + i * 4] << 8) | d[5 + i * 4]);

        if (addr < 1u || addr > MOTOR_NUM) continue;
        const uint8_t idx = (uint8_t)(addr - 1u);
        if (first == 0xFF) first = idx;

        const float mm = (float)raw / 100.0f;
        dist[i] = (dir == 0u) ? mm : -mm;
    }

    /* 本版要求电机地址连续 (起始 = 第一个地址), 否则整帧拒绝 */
    if (first == 0xFF) return;
    (void)Linkage_Start(relay_ch, first, count, dist);
}

/**
 * @brief 闭环控制启动: 可选 gain(2)×1000; 无数据段用默认增益
 * @param target CLOSED_LOOP_ARM / CLOSED_LOOP_HAND
 */
static void _h_closed_loop(ClosedLoopTarget_t target, const uint8_t *d, uint8_t len)
{
    float gain = 0.0f;   /* 0 → 由 ClosedLoop_Start 取默认 */

    if (len >= 2u) {
        const int16_t g = (int16_t)(((uint16_t)d[0] << 8) | d[1]);
        gain = (float)g / 1000.0f;
    }
    /* 自适应鲁棒控制 (ARPS): 0x15 启动臂体 (1~6), 0x2D 启动灵巧手 (7~12)。
     * 启动前要求已使能、机构静止、反馈有效; 否则 ARPS_Start 返回 false 且
     * 不产生运动指令。故障时控制环自动停电机并锁存, 需重新下发本命令。 */
    if (target == CLOSED_LOOP_ARM) {
        (void)ARPS_Start(0u, gain);
    } else if (target == CLOSED_LOOP_HAND) {
        (void)ARPS_Start((uint8_t)(MOTOR_HAND_FIRST_ID - 1u), gain);
    }
}

/** @brief 版本/能力查询: client_ver(1) → 回握手应答帧(携带本机版本/通道数) */
static void _h_handshake(const uint8_t *d, uint8_t len)
{
    (void)d;
    if (len < 1) return;

    uint8_t ack[16];
    const uint16_t n = cmd_packer_pack_handshake_ack(ack);
    if (n > 0 && n <= (uint16_t)sizeof(ack)) {
        Usart_SendString(&huart1, ack, n);      /* 上位机链路 = USART1 */
    }
}

/**
 * @brief 解析并执行控制指令
 *
 * 下行有两种帧头, 布局相同, 按帧头分发:
 *   0xAA → 臂体指令 (功能码 PROTO_C_*, 本函数内联处理)
 *   0xCC → 数据读取 (传感器/感知/握手)
 */
static void pc_cmd_parse_and_execute(uint16_t frame_len)
{
    uint8_t magic;
    uint8_t func;
    const uint8_t *d;
    uint8_t data_len;

    /* 帧结构校验 (帧头 / 长度一致性) 统一交给 proto 层 */
    if (!proto_parse_downlink(s_ctrlBuf, frame_len, &magic, &func, &d, &data_len))
        return;

    switch (magic)
    {
        /* ==================== 0xAA 外设控制协议 ==================== */
        case PROTO_CTRL_MAGIC:
            switch (func)
            {
                /* ---------- 0x0_ 系统控制 (驱动箱) ---------- */
                case PROTO_C_SYS_MOTOR_OFF:     /* 0x00 */
                    _h_motor_disable();  break;
                case PROTO_C_SYS_MOTOR_ON:      /* 0x01 */
                    _h_motor_enable();   break;
                case PROTO_C_SYS_MOTOR_STOP:    /* 0x02 */
                    motor_stop_all();    break;
                case PROTO_C_SYS_MOTOR_SINGLE:  /* 0x03 单路电机 */
                    _h_motor_single(d, data_len); break;
                case PROTO_C_SYS_MOTOR_MULTI:   /* 0x04 多路电机 */
                    _h_motor_custom(d, data_len); break;
                case PROTO_C_SYS_MOTOR_SYNC:    /* 0x05 区间同步 */
                    _h_motor_sync(d, data_len);   break;
                case PROTO_C_SYS_LINKAGE:       /* 0x06 联动控制 */
                    _h_linkage(d, data_len);      break;
                case PROTO_C_SYS_RELAY_SET:     /* 0x07 继电器单路 */
                    _h_relay_set(d, data_len);    break;
                case PROTO_C_SYS_RELAY_BOTH:    /* 0x08 继电器双路 */
                    _h_relay_set_both(d, data_len); break;
                case PROTO_C_SYS_RELAY_OFF:     /* 0x09 继电器全断 */
                    Relay_AllOff();               break;

                /* ---------- 0x1_ 臂体电机 (1~6) ---------- */
                case PROTO_C_ARM_EXEC:          /* 0x10 六电机整体执行 */
                    _h_arm_exec(d, data_len);     break;
                case PROTO_C_MOTOR_DEMO:        /* 0x11 动作组演示 */
                    action_group_demo();          break;
                case PROTO_C_SYS_ARM_CLOSED:    /* 0x15 臂体闭环 */
                    _h_closed_loop(CLOSED_LOOP_ARM, d, data_len); break;

                /* ---------- 0x2_ 灵巧手 (7~12) ----------
                 * 0x2C 六电机整体执行走 Motor 层 (按电机索引直接同步);
                 * 0x2D 闭环; 其余 0x20~0x2B 的业务处理在 DHand.c。 */
                case PROTO_C_HAND_EXEC:         /* 0x2C */
                    _h_hand_exec(d, data_len);    break;
                case PROTO_C_SYS_HAND_CLOSED:   /* 0x2D 灵巧手闭环 */
                    _h_closed_loop(CLOSED_LOOP_HAND, d, data_len); break;

                default:
                    /* 灵巧手区间 0x20~0x2F 落在 DHand 模块内 */
                    if (func >= PROTO_C_FINGER_BEND && func <= PROTO_C_HAND_CLOSED) {
                        (void)DHand_HandleCommand(func, d, data_len);
                    }
                    break;
            }
            break;

        /* ==================== 0xCC 数据读取协议 ==================== */
        case PROTO_READ_MAGIC:
            switch (func)
            {
                /* ---------- 0x0_ 系统 ---------- */
                case PROTO_R_SYS_HANDSHAKE:     /* 0x00 版本/能力查询 */
                    _h_handshake(d, data_len);    break;

                /* ---------- 0x1_ 张力感知 ---------- */
                case PROTO_R_PERCEPT_ZERO:      /* 0x10 */
                    perception_capture_baseline(); break;

                /* ---------- 0x2_ 传感器 ---------- */
                case PROTO_R_SENSOR_INIT:       /* 0x20 */
                    sensor_init();                break;
                case PROTO_R_SENSOR_READ:       /* 0x21 id(1) */
                    if (data_len >= 1) {
                        sensor_single_read(d[0]);
                    }
                    break;
                case PROTO_R_SENSOR_READ_ALL:   /* 0x22 */
                    sensor_multi_read();          break;
                case PROTO_R_SENSOR_CAL:        /* 0x23 id(1) weight(2) */
                    if (data_len >= 3) {
                        sensor_cal(d[0], (uint16_t)(((uint16_t)d[1] << 8) | d[2]));
                    }
                    break;

                default:
                    break;
            }
            break;

        default:
            break;
    }
}

/**
 * @brief 上位机指令解析函数 (PC -> STM32)，将电机数据存入临时数据缓冲区，用于后续执行
 * @param byte 接收到的单字节数据
 */
void pc_cmd_parser_feed_byte(uint8_t byte)
{
    uint8_t receive = byte;

    switch (s_ctrlState)
    {
        case CMD_STATE_HEAD:
            /* 同步帧头: 0xAA 外设控制 / 0xCC 数据读取, 判定统一由 proto 层提供 */
            if (proto_is_downlink_magic(receive))
            {
                // 解析下一个字节，并将帧头存入发送数据缓冲区
                s_ctrlBuf[PROTO_DL_IDX_MAGIC] = receive;
                s_ctrlIdx = 1;
                s_ctrlState = CMD_STATE_FUNC;
            }
            break;

        /* 根据帧头进行不同的控制操作 */
        case CMD_STATE_FUNC:
            /* 保存功能码 */
            s_ctrlBuf[PROTO_DL_IDX_FUNC] = receive;
            s_ctrlLen = 2;
    		s_ctrlState = CMD_STATE_LEN;
            break;

        case CMD_STATE_LEN:
            s_ctrlLen = receive;
            s_ctrlBuf[PROTO_DL_IDX_LEN] = receive;

            if ((uint16_t)(PROTO_DL_OVERHEAD + s_ctrlLen) > CTRL_BUF_SIZE)
            {
                pc_cmd_parser_reset();
                break;
            }

            s_ctrlIdx = PROTO_DL_HDR_LEN;
            s_ctrlState = (s_ctrlLen == 0) ? CMD_STATE_CHECK : CMD_STATE_DATA;
            break;

        case CMD_STATE_DATA:
            s_ctrlBuf[s_ctrlIdx++] = receive;

            if (s_ctrlIdx >= (uint16_t)(PROTO_DL_HDR_LEN + s_ctrlLen)) // 去除校验位
            {
                s_ctrlState = CMD_STATE_CHECK;
            }
            break;

        case CMD_STATE_CHECK:
            s_ctrlBuf[s_ctrlIdx] = receive; // 存入校验位

            if (proto_verify_frame(s_ctrlBuf, (uint16_t)(s_ctrlIdx + 1u))) {
                is_connected = true; // 收到暗号，解锁连接
                pc_cmd_parse_and_execute((uint16_t)(s_ctrlIdx + 1u));
            }
            pc_cmd_parser_reset();
            break;

        default:
            pc_cmd_parser_reset();
            break;
    }
}

/**
 * @brief 重置上位机指令解析器
 */
void pc_cmd_parser_reset_all(void) {
    pc_cmd_parser_reset();
}