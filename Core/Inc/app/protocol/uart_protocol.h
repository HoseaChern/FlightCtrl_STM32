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
    int16_t roll_cdeg;
    int16_t pitch_cdeg;
    int16_t yaw_cdeg;
    uint16_t throttle_us;
    uint8_t cmd;
    uint32_t tick;
} UartProtocolSetpoint;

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
uint8_t UartProtocol_SimReady(void);
uint32_t UartProtocol_GetSensorAgeMs(void);
uint32_t UartProtocol_GetSetpointAgeMs(void);
UartProtocolStats UartProtocol_GetStats(void);

#endif
