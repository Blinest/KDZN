/**
 * @file proto.h
 * @brief 通信协议层（V2）—— 帧封装 + 设备 ID 扩展
 *
 * ---------------------------------------------------------------------------
 * 本文件是**唯一的协议定义来源**：帧头、设备 ID、功能码、帧布局、封装/解析
 * 全部集中在此，其余模块（pc_cmd_parser.c / cmd_packer.c / ...）只引用不定义。
 *
 * 下行 (上位机 → 下位机):  0xAA
 *   [0] 0xAA | [1] 功能码 | [2] LEN | [3..] DATA | [..] SUM
 *
 * 上行 (下位机 → 上位机):  0x55
 *   [0] 0x55 | [1] DEV | [2] FUNC | [3] LEN | [4..] DATA | [..] SUM
 *              ↑
 *              设备/模块 ID：不同设备 → 上位机分派到不同渲染界面
 *
 * 上行 legacy (V1, 例如灵巧手) 0xBB —— 仅为**向下兼容上位机**保留的帧头常量，
 * 本工程当前不发此类帧；版本判断由上位机按帧头完成。
 *   [0] 0xBB | [1] 功能码 | [2] LEN | [3..] DATA | [..] SUM
 *
 *   SUM = 前面所有字节之和 & 0xFF
 *   LEN = 数据段字节数 (不含帧头/功能码/长度/校验)
 *
 * ---------------------------------------------------------------------------
 * 扩展方式:
 *   1) 新设备只需分配一个 DEV ID, 上位机按 DEV 路由到对应界面, 内核不需改动;
 *   2) 设备内新增帧类型用该设备下的 FUNC 编号, 互不干扰;
 *   3) 预分配区间: 0x00~0x0F 核心自有 | 0x10~0x7F 外设 |
 *                  0x80~0xFE 实验/厂商扩展 | 0xFF 全局广播
 *
 * @date 2026-10-04
 */
#ifndef __PROTO_H
#define __PROTO_H

#include <stdint.h>
#include <stdbool.h>
/* 功能码与帧头统一定义在 protocol/protocol_defs.h */
#include "protocol/protocol_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== 帧头 ==================== */
/* 下行按用途分两类: 0xAA 外设控制 / 0xCC 数据读取 (见 protocol_defs.h) */
#define PROTO_DOWNLINK_MAGIC   PROTO_CTRL_MAGIC   /* 兼容旧名: 外设控制帧头 */
#define PROTO_HAND_MAGIC       PROTO_CTRL_MAGIC   /* 兼容旧名: 灵巧手已并入 0xAA */

#define PROTO_UPLINK_MAGIC_V2  0x55u   /* 下位机 → 上位机 (V2, 两套设备共用上行) */
#define PROTO_UPLINK_MAGIC_V1  0xBBu   /* 下位机 → 上位机 (V1 legacy) */

/* ---------------------------------------------------------------------------
 * 帧头使用一览 (勿混用):
 *   下行 0xAA —— 外设控制协议: 电机运动/使能/急停/灵巧手/继电器/配置标定
 *                功能码见 PROTO_C_* (0x00~0x5F)
 *   下行 0xCC —— 数据读取协议: 传感器读取/初始化、张力零点、版本握手
 *                功能码见 PROTO_R_* (0x00~0x2F)
 *   上行 0x55 —— 下位机 → 上位机, 由 [1] DEV 字段区分模块
 *   上行 0xBB —— V1 legacy 上行, 本工程当前不使用
 * 注: 0xBB 仅在上行方向作为 legacy 帧头, 下行方向已不再使用。
 * ------------------------------------------------------------------------- */

/* 协议版本 (用于握手应答的 ver 字段) */
#define PROTO_VERSION          3u

/* ==================== 下行帧布局 (0xAA / 0xCC 同构) ====================
 *   [0] 帧头 | [1] 功能码 | [2] LEN | [3..3+LEN-1] DATA | [3+LEN] SUM       */
#define PROTO_DL_IDX_MAGIC     0u   /* 帧头 */
#define PROTO_DL_IDX_FUNC      1u   /* 功能码 */
#define PROTO_DL_IDX_LEN       2u   /* 数据段长度 */
#define PROTO_DL_IDX_DATA      3u   /* 数据段起点 */
#define PROTO_DL_HDR_LEN       3u   /* 帧头 + 功能码 + 长度 */
#define PROTO_DL_OVERHEAD      4u   /* 帧头 + 功能码 + 长度 + 校验 */
#define PROTO_DL_MAX_DATA      255u /* LEN 字段上限 */

/* ==================== 上行帧布局 (0x55) ====================
 *   [0] 0x55 | [1] DEV | [2] FUNC | [3] LEN | [4..4+LEN-1] DATA | [4+LEN] SUM */
#define PROTO_UL_IDX_MAGIC     0u   /* 帧头 */
#define PROTO_UL_IDX_DEV       1u   /* 设备 / 模块 ID */
#define PROTO_UL_IDX_FUNC      2u   /* 功能码 */
#define PROTO_UL_IDX_LEN       3u   /* 数据段长度 */
#define PROTO_UL_IDX_DATA      4u   /* 数据段起点 */
#define PROTO_UL_HDR_LEN       4u   /* 帧头 + DEV + FUNC + 长度 */
#define PROTO_UL_OVERHEAD      5u   /* 帧头 + DEV + FUNC + 长度 + 校验 */
#define PROTO_UL_MAX_DATA      255u /* LEN 字段上限 */

/* ==================== 上行设备 / 模块 ID ====================
 * 上位机凭此字段把帧分派给不同界面渲染。 */
typedef enum {
    PROTO_DEV_SYS     = 0x00,  /* 主控系统: 握手应答 / ACK / 错误 */
    PROTO_DEV_DRIVE   = 0x01,  /* 电机驱动: 系统状态帧 */
    PROTO_DEV_TENSION = 0x02,  /* 张力感知: 感知帧 */
    PROTO_DEV_CALIB   = 0x03,  /* 标定: 事件帧 */
    PROTO_DEV_IMU     = 0x04,  /* 预留: 姿态/IMU */
    PROTO_DEV_END     = 0x05,  /* 预留: 末端/喷管 */
    /* 0x10 ~ 0x7F 外设 | 0x80 ~ 0xFE 实验扩展 | 0xFF 全局 */
} ProtoDevice_t;

/* ==================== 各设备下的功能码 ==================== */
#define PROTO_F_SYS_HANDSHAKE_ACK  0x00u  /* DEV_SYS     : 握手应答 */
#define PROTO_F_SYS_ACK            0x01u  /* DEV_SYS     : 通用 ACK/NAK */
#define PROTO_F_SYS_ERROR          0xFFu  /* DEV_SYS     : 错误告警 */

#define PROTO_F_DRIVE_STATUS       0x00u  /* DEV_DRIVE   : 系统状态帧  L=85 */
#define PROTO_F_TENSION_PERCEPT    0x00u  /* DEV_TENSION : 张力感知帧  L=50 */
#define PROTO_F_CALIB_EVENT        0x00u  /* DEV_CALIB   : 标定事件帧  L=3  */

/* 功能码分区见 protocol/protocol_defs.h: 0xAA 外设控制 / 0xCC 数据读取 */

/* ==================== 帧封装 / 解析 ==================== */

/* 下行解析缓冲区容量: 最大帧 = 帧头(1)+功能(1)+长度(1)+255+校验(1) = 259 */
#define PROTO_DL_BUF_SIZE      (PROTO_DL_OVERHEAD + PROTO_DL_MAX_DATA)

/** 校验和: 数据段 [0..n-1] 逐字节求和取低 8 位 */
uint8_t proto_checksum(const uint8_t *buf, uint16_t n);

/** 计算并追加校验和: 把 out[0..len-1] 之和的低 8 位写入 out[len], 返回 len+1 */
uint16_t proto_append_checksum(uint8_t *out, uint16_t len);

/**
 * @brief 校验一帧下行数据 (含校验位), 即 buf[0..n-1] 满足 sum(buf[0..n-2]) & 0xFF == buf[n-1]
 * @param frame 完整帧 (最后一个字节为校验位)
 * @param n     帧总长
 * @return true = 校验通过
 */
bool proto_verify_frame(const uint8_t *frame, uint16_t n);

/**
 * @brief 判断某字节是否为合法的下行帧头 (0xAA 外设控制 / 0xCC 数据读取)
 * @return true = 可作为下行帧起始同步字节
 */
bool proto_is_downlink_magic(uint8_t b);

/**
 * @brief 解析一条完整下行命令帧 (调用者保证 n >= PROTO_DL_OVERHEAD 且已通过校验)
 *
 * 两种帧头共用同一布局, 故本函数同时接受 0xAA 与 0xBB,
 * 并通过 magic 输出区分命令归属 (臂体 / 灵巧手)。
 *
 * @param in     完整下行帧 (0xAA 或 0xCC 帧头)
 * @param n      帧总长
 * @param magic  [out] 帧头 (可为 NULL), 用于分发到对应的命令处理模块
 * @param func   [out] 功能码
 * @param data   [out] 数据段指针 (指向 in 内部, 可为 NULL)
 * @param len    [out] 数据段长度
 * @return true = 帧结构合法
 */
bool proto_parse_downlink(const uint8_t *in, uint16_t n,
                          uint8_t *magic, uint8_t *func,
                          const uint8_t **data, uint8_t *len);

/**
 * @brief 封装一帧 V1 legacy 上行数据: [0xBB][func][LEN][DATA][SUM]
 * @param out     输出缓冲区 (建议 >= n + 4)
 * @param func    功能码
 * @param payload 数据段 (可为 NULL, n=0)
 * @param n       数据段字节数 (<= 255)
 * @return 总帧长; 参数非法返回 0
 */
uint16_t proto_pack_uplink_v1(uint8_t *out, uint8_t func,
                              const uint8_t *payload, uint16_t n);

/**
 * @brief 封装一帧上行数据
 * @param out     输出缓冲区 (建议 >= n + 5)
 * @param dev     设备 ID (ProtoDevice_t)
 * @param func    该设备下的功能码
 * @param payload 数据段 (可为 NULL, n=0)
 * @param n       数据段字节数 (<= 255)
 * @return 总帧长; 参数非法返回 0
 */
uint16_t proto_pack_uplink(uint8_t *out, uint8_t dev, uint8_t func,
                           const uint8_t *payload, uint16_t n);

#ifdef __cplusplus
}
#endif

#endif /* __PROTO_H */
