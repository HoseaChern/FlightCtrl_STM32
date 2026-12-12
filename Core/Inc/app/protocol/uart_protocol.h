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
} UartProtocolSensor;

typedef struct {
    int16_t roll_cdeg;
    int16_t pitch_cdeg;
    int16_t yaw_cdeg;
    uint16_t throttle_us;
    uint8_t cmd;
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
void UartProtocol_SendTelemetry(uint8_t flags);
void UartProtocol_SendStatus(uint8_t state, uint8_t flags);

void UartProtocol_GetSensor(UartProtocolSensor* out);
void UartProtocol_GetSetpoint(UartProtocolSetpoint* out);
UartProtocolStats UartProtocol_GetStats(void);

#endif
