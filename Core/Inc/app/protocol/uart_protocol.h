/**
 * @file uart_protocol.h
 * @brief USART6 20 字节定长帧协议接口.
 *
 * 上行 0x01 IMU, 0x05 位姿, 0x06 姿态; 下行 0x02 遥测, 0x04 状态;
 * 仿真指令为 0x03. 帧格式与字段定义见 docs/protocol.md.
 */

#ifndef APP_PROTOCOL_UART_PROTOCOL_H
#define APP_PROTOCOL_UART_PROTOCOL_H

#include <stdint.h>

#define UART_PROTO_FRAME_LEN 20U

typedef struct {
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
    uint32_t tick;
} UartProtocolSensor;

typedef struct {
    int8_t dir_north;
    int8_t dir_east;
    uint16_t speed_cms;
    int8_t dir_up;
    uint16_t speed_v_cms;
    uint8_t mode;
    uint32_t tick;
} UartProtocolSetpoint;

typedef struct {
    int16_t x_cm;
    int16_t y_cm;
    int16_t z_cm;
    int16_t vx_cms;
    int16_t vy_cms;
    int16_t vz_cms;
    uint32_t tick;
} UartProtocolPose;

typedef struct {
    int16_t roll_cdeg;
    int16_t pitch_cdeg;
    int16_t yaw_cdeg;
    int16_t p_ddps;
    int16_t q_ddps;
    int16_t r_ddps;
    uint32_t tick;
} UartProtocolAttitude;

typedef struct {
    uint32_t valid;
    uint32_t checksum_error;
    uint32_t lost;
    uint32_t overflow;
    uint32_t tx_drop;
    uint8_t last_cnt;
} UartProtocolStats;

void UartProtocol_Init(void);
void UartProtocol_Process(void);
void UartProtocol_ProcessTx(void);
void UartProtocol_SendTelemetry(
    const uint16_t pwm_us[4], uint8_t mode, uint8_t flags, uint16_t ctrl_time_100us
);
void UartProtocol_SendStatus(uint8_t state, uint8_t flags);

uint8_t UartProtocol_GetSensor(UartProtocolSensor* out);
uint8_t UartProtocol_GetSetpoint(UartProtocolSetpoint* out);
uint8_t UartProtocol_GetPose(UartProtocolPose* out);
uint8_t UartProtocol_GetAttitude(UartProtocolAttitude* out);
uint32_t UartProtocol_GetPoseAgeMs(void);
uint8_t UartProtocol_SimReady(void);
uint32_t UartProtocol_GetSensorAgeMs(void);
uint32_t UartProtocol_GetSetpointAgeMs(void);
UartProtocolStats UartProtocol_GetStats(void);

#endif
