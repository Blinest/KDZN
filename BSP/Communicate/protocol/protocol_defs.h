#ifndef __PROTOCOL_DEFS_H
#define __PROTOCOL_DEFS_H

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_CTRL_MAGIC       0xAAu
#define PROTO_READ_MAGIC       0xCCu

#define PROTO_C_SYS_MOTOR_OFF      0x00u
#define PROTO_C_SYS_MOTOR_ON       0x01u
#define PROTO_C_SYS_MOTOR_STOP     0x02u

#define PROTO_C_SYS_MOTOR_SINGLE   0x03u

#define PROTO_C_SYS_MOTOR_MULTI    0x04u

#define PROTO_C_SYS_MOTOR_SYNC     0x05u

#define PROTO_C_SYS_LINKAGE        0x06u

#define PROTO_C_SYS_RELAY_SET      0x07u
#define PROTO_C_SYS_RELAY_BOTH     0x08u
#define PROTO_C_SYS_RELAY_OFF      0x09u

#define PROTO_C_SYS_ARM_CLOSED     0x15u
#define PROTO_C_SYS_HAND_CLOSED    0x2Du

#define PROTO_C_ARM_EXEC           0x10u
#define PROTO_C_MOTOR_DEMO         0x11u

#define PROTO_C_FINGER_BEND        0x20u

#define PROTO_C_FINGER_CUSTOM      0x22u
#define PROTO_C_FINGER_DEMO        0x23u
#define PROTO_C_FINGER_STRAIGHT    0x24u
#define PROTO_C_HAND_MOTOR_ON      0x25u
#define PROTO_C_HAND_MOTOR_OFF     0x26u
#define PROTO_C_HAND_MOTOR_STOP    0x27u

#define PROTO_C_PALM_BEND          0x28u
#define PROTO_C_PALM_STRAIGHT      0x29u
#define PROTO_C_PALM_OPEN          0x2Au
#define PROTO_C_PALM_CLOSE         0x2Bu

#define PROTO_C_HAND_EXEC          0x2Cu

#define PROTO_C_HAND_CLOSED        0x2Du

#define PROTO_R_SYS_HANDSHAKE      0x00u

#define PROTO_R_PERCEPT_ZERO       0x10u

#define PROTO_R_SENSOR_INIT        0x20u
#define PROTO_R_SENSOR_READ        0x21u
#define PROTO_R_SENSOR_READ_ALL    0x22u
#define PROTO_R_SENSOR_CAL         0x23u

#ifdef __cplusplus
}
#endif

#endif
