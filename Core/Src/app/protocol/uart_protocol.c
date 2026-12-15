/**
 * @file uart_protocol.c
 * @brief USART6 20 字节定长帧的接收, 解析, 组帧与发送.
 *
 * 接收使用 DMA 循环缓冲 + 空闲中断, 再搬入软件环形缓冲; 解析器按
 * 帧头, 长度, 载荷, 异或校验五态推进, 状态处理函数由函数指针表分派.
 * 发送使用 4 深队列与 DMA. 四个报文槽 (0x06/0x05/0x01/0x03) 各自检查
 * CNT 连续性统计丢帧.
 */

#include "app/protocol/uart_protocol.h"

#include <string.h>

#include "FreeRTOS.h"
#include "app/app_counters.h"
#include "main.h"
#include "task.h"
#include "usart.h"

#define UART_PROTO_HEAD1 0xAAU
#define UART_PROTO_HEAD2 0x55U
#define UART_PROTO_ID_SENSOR 0x01U
#define UART_PROTO_ID_TELEMETRY 0x02U
#define UART_PROTO_ID_SETPOINT 0x03U
#define UART_PROTO_ID_STATUS 0x04U
#define UART_PROTO_ID_POSE 0x05U
#define UART_PROTO_ID_ATTITUDE 0x06U

#define UART_RX_DMA_SIZE 256U
#define UART_RING_SIZE 1024U
#define UART_RING_MASK (UART_RING_SIZE - 1U)
#define UART_TX_QUEUE_SIZE 4U
#define UART_TX_QUEUE_MASK (UART_TX_QUEUE_SIZE - 1U)
#define UART_SIM_TIMEOUT_MS 100U
#define UART_SIM_CONFIRM_FRAMES 3U

typedef enum { RX_HEAD1 = 0, RX_HEAD2, RX_LEN, RX_BODY, RX_CHECKSUM, RX_STATE_COUNT } RxState;
typedef void (*RxStateHandler)(uint8_t byte);

static DMA_HandleTypeDef hdma_usart6_rx;
static DMA_HandleTypeDef hdma_usart6_tx;
static uint8_t rx_dma_buf[UART_RX_DMA_SIZE];
static uint8_t tx_dma_buf[UART_PROTO_FRAME_LEN];
static uint8_t tx_queue[UART_TX_QUEUE_SIZE][UART_PROTO_FRAME_LEN];
static volatile uint8_t tx_head;
static volatile uint8_t tx_tail;
static volatile uint8_t tx_busy;
static uint16_t rx_old_pos;

static uint8_t ring_buf[UART_RING_SIZE];
static volatile uint16_t ring_head;
static volatile uint16_t ring_tail;

static uint8_t frame[UART_PROTO_FRAME_LEN];
static uint16_t frame_idx;
static RxState rx_state;

static UartProtocolSensor sensor;
static UartProtocolSetpoint setpoint;
static UartProtocolPose pose;
static UartProtocolAttitude attitude_frame;
static UartProtocolStats stats;
static uint8_t last_cnt[4];
static uint8_t have_last[4];
static uint8_t tx_cnt;
static uint8_t status_cnt;
static uint8_t sensor_streak;
static uint32_t sensor_last_tick;

/** @brief 小端两字节转无符号 16 位. */
static uint16_t rd_u16(const uint8_t* p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/** @brief 无符号 16 位按小端写入两字节. */
static void wr_u16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

/** @brief 向软件环形缓冲区压入一个字节, 满时计入 overflow. */
static void ring_push(uint8_t byte) {
    uint16_t next = (uint16_t)((ring_head + 1U) & UART_RING_MASK);
    if (next == ring_tail) {
        stats.overflow++;
        return;
    }
    ring_buf[ring_head] = byte;
    ring_head = next;
}

/** @brief 把 DMA 循环缓冲的一段搬到软件环形缓冲. */
static void ring_push_range(uint16_t start, uint16_t len) {
    for (uint16_t i = 0U; i < len; i++) {
        ring_push(rx_dma_buf[(start + i) % UART_RX_DMA_SIZE]);
    }
}

/** @brief 按报文 ID 分发已校验帧.
 *
 * 0x06 姿态, 0x05 位姿与 0x01 IMU 在临界区写入共享结构; 0x03 指令直接
 * 覆盖; 之后检查 CNT 连续性并更新接收计数.
 */
static void dispatch_frame(void) {
    uint8_t id = frame[3];
    uint8_t cnt = frame[4];
    uint8_t slot = 3U;
    uint32_t now = xTaskGetTickCount();

    if (id == UART_PROTO_ID_ATTITUDE) {
        slot = 0U;
        taskENTER_CRITICAL();
        attitude_frame.roll_cdeg = (int16_t)rd_u16(&frame[5]);
        attitude_frame.pitch_cdeg = (int16_t)rd_u16(&frame[7]);
        attitude_frame.yaw_cdeg = (int16_t)rd_u16(&frame[9]);
        attitude_frame.p_ddps = (int16_t)rd_u16(&frame[11]);
        attitude_frame.q_ddps = (int16_t)rd_u16(&frame[13]);
        attitude_frame.r_ddps = (int16_t)rd_u16(&frame[15]);
        attitude_frame.tick = now;
        taskEXIT_CRITICAL();
    } else if (id == UART_PROTO_ID_POSE) {
        slot = 2U;
        taskENTER_CRITICAL();
        pose.x_cm = (int16_t)rd_u16(&frame[5]);
        pose.y_cm = (int16_t)rd_u16(&frame[7]);
        pose.z_cm = (int16_t)rd_u16(&frame[9]);
        pose.vx_cms = (int16_t)rd_u16(&frame[11]);
        pose.vy_cms = (int16_t)rd_u16(&frame[13]);
        pose.vz_cms = (int16_t)rd_u16(&frame[15]);
        pose.tick = now;
        taskEXIT_CRITICAL();
    } else if (id == UART_PROTO_ID_SENSOR) {
        slot = 1U;
        taskENTER_CRITICAL();
        sensor.ax = (int16_t)rd_u16(&frame[5]);
        sensor.ay = (int16_t)rd_u16(&frame[7]);
        sensor.az = (int16_t)rd_u16(&frame[9]);
        sensor.gx = (int16_t)rd_u16(&frame[11]);
        sensor.gy = (int16_t)rd_u16(&frame[13]);
        sensor.gz = (int16_t)rd_u16(&frame[15]);
        sensor.tick = now;
        taskEXIT_CRITICAL();

        if ((now - sensor_last_tick) > UART_SIM_TIMEOUT_MS) {
            sensor_streak = 0U;
        }
        if (sensor_streak < UART_SIM_CONFIRM_FRAMES) {
            sensor_streak++;
        }
        sensor_last_tick = now;
    } else if (id == UART_PROTO_ID_SETPOINT) {
        slot = 3U;
        taskENTER_CRITICAL();
        setpoint.dir_north = (int8_t)frame[5];
        setpoint.dir_east = (int8_t)frame[6];
        setpoint.speed_cms = rd_u16(&frame[7]);
        setpoint.dir_up = (int8_t)frame[9];
        setpoint.speed_v_cms = rd_u16(&frame[10]);
        setpoint.mode = frame[12];
        setpoint.tick = now;
        taskEXIT_CRITICAL();
    } else {
        return;
    }

    if (have_last[slot] != 0U && cnt != (uint8_t)(last_cnt[slot] + 1U)) {
        stats.lost++;
    }
    last_cnt[slot] = cnt;
    have_last[slot] = 1U;
    stats.last_cnt = cnt;
    stats.valid++;
    AppCounters_Increment(APP_COUNTER_RX);
}

/** @brief RX_HEAD1: 寻找第一个帧头 0xAA. */
static void rx_state_head1(uint8_t byte) {
    if (byte == UART_PROTO_HEAD1) {
        frame[0] = byte;
        rx_state = RX_HEAD2;
    }
}

/** @brief RX_HEAD2: 寻找第二个帧头 0x55, 失败退回 RX_HEAD1. */
static void rx_state_head2(uint8_t byte) {
    if (byte == UART_PROTO_HEAD2) {
        frame[1] = byte;
        rx_state = RX_LEN;
    } else {
        rx_state = RX_HEAD1;
    }
}

/** @brief RX_LEN: 确认长度等于 20, 失败退回 RX_HEAD1. */
static void rx_state_len(uint8_t byte) {
    if (byte == UART_PROTO_FRAME_LEN) {
        frame[2] = byte;
        frame_idx = 3U;
        rx_state = RX_BODY;
    } else {
        rx_state = RX_HEAD1;
    }
}

/** @brief RX_BODY: 写入 ID, CNT 与 14 字节载荷共 16 字节. */
static void rx_state_body(uint8_t byte) {
    frame[frame_idx++] = byte;
    if (frame_idx == (UART_PROTO_FRAME_LEN - 1U)) {
        rx_state = RX_CHECKSUM;
    }
}

/** @brief RX_CHECKSUM: 校验整帧异或为 0 后分发, 随后回到 RX_HEAD1. */
static void rx_state_checksum(uint8_t byte) {
    uint8_t sum = 0U;
    frame[UART_PROTO_FRAME_LEN - 1U] = byte;
    for (uint16_t i = 0U; i < UART_PROTO_FRAME_LEN; i++) {
        sum ^= frame[i];
    }
    if (sum == 0U) {
        dispatch_frame();
    } else {
        stats.checksum_error++;
    }
    rx_state = RX_HEAD1;
}

/** @brief 接收状态处理函数表, 与 RxState 枚举一一对应. */
static const RxStateHandler rx_state_handler_table[RX_STATE_COUNT] = {
    [RX_HEAD1] = rx_state_head1,
    [RX_HEAD2] = rx_state_head2,
    [RX_LEN] = rx_state_len,
    [RX_BODY] = rx_state_body,
    [RX_CHECKSUM] = rx_state_checksum,
};

/** @brief 单字节接收状态机, 按当前状态查函数指针表. */
static void rx_byte(uint8_t byte) {
    if ((uint32_t)rx_state >= (uint32_t)RX_STATE_COUNT) {
        rx_state = RX_HEAD1;
        return;
    }
    rx_state_handler_table[rx_state](byte);
}

/** @brief 配置 USART6 RX/TX DMA, 中断与接收状态. */
void UartProtocol_Init(void) {
    __HAL_RCC_DMA2_CLK_ENABLE();

    hdma_usart6_rx.Instance = DMA2_Stream1;
    hdma_usart6_rx.Init.Channel = DMA_CHANNEL_5;
    hdma_usart6_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart6_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart6_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart6_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart6_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart6_rx.Init.Mode = DMA_CIRCULAR;
    hdma_usart6_rx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_usart6_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart6_rx) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(&huart6, hdmarx, hdma_usart6_rx);

    hdma_usart6_tx.Instance = DMA2_Stream6;
    hdma_usart6_tx.Init.Channel = DMA_CHANNEL_5;
    hdma_usart6_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart6_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart6_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart6_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart6_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart6_tx.Init.Mode = DMA_NORMAL;
    hdma_usart6_tx.Init.Priority = DMA_PRIORITY_MEDIUM;
    hdma_usart6_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart6_tx) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(&huart6, hdmatx, hdma_usart6_tx);

    HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
    HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);

    tx_head = 0U;
    tx_tail = 0U;
    tx_busy = 0U;
    tx_cnt = 0U;
    status_cnt = 0U;
    rx_old_pos = 0U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart6, rx_dma_buf, UART_RX_DMA_SIZE) != HAL_OK) {
        Error_Handler();
    }
}

/** @brief 把软件环形缓冲中的字节送入解析状态机. */
void UartProtocol_Process(void) {
    while (ring_tail != ring_head) {
        uint8_t byte = ring_buf[ring_tail];
        ring_tail = (uint16_t)((ring_tail + 1U) & UART_RING_MASK);
        rx_byte(byte);
    }
}

/** @brief 计算并填写异或校验字节. */
static void tx_finalize(uint8_t frame[UART_PROTO_FRAME_LEN]) {
    frame[UART_PROTO_FRAME_LEN - 1U] = 0U;
    for (uint16_t i = 0U; i < (UART_PROTO_FRAME_LEN - 1U); i++) {
        frame[UART_PROTO_FRAME_LEN - 1U] ^= frame[i];
    }
}

/** @brief 把完整帧压入发送队列, 满时计入 tx_drop 并丢弃. */
static void tx_enqueue(const uint8_t frame[UART_PROTO_FRAME_LEN]) {
    taskENTER_CRITICAL();
    uint8_t next = (uint8_t)((tx_head + 1U) & UART_TX_QUEUE_MASK);
    if (next == tx_tail) {
        stats.tx_drop++;
        taskEXIT_CRITICAL();
        return;
    }
    memcpy(tx_queue[tx_head], frame, UART_PROTO_FRAME_LEN);
    tx_head = next;
    AppCounters_Increment(APP_COUNTER_TX);
    taskEXIT_CRITICAL();
}

/** @brief 队列非空且串口空闲时启动一次 DMA 发送. */
void UartProtocol_ProcessTx(void) {
    if (tx_busy != 0U || huart6.gState != HAL_UART_STATE_READY) {
        return;
    }

    taskENTER_CRITICAL();
    if (tx_head == tx_tail) {
        taskEXIT_CRITICAL();
        return;
    }
    memcpy(tx_dma_buf, tx_queue[tx_tail], UART_PROTO_FRAME_LEN);
    tx_tail = (uint8_t)((tx_tail + 1U) & UART_TX_QUEUE_MASK);
    tx_busy = 1U;
    taskEXIT_CRITICAL();

    if (HAL_UART_Transmit_DMA(&huart6, tx_dma_buf, UART_PROTO_FRAME_LEN) != HAL_OK) {
        tx_busy = 0U;
        stats.tx_drop++;
    }
}

/** @brief 组装 0x02 遥测帧: 四路 PWM, 控制模式, flags, 接收计数与控制耗时. */
void UartProtocol_SendTelemetry(
    const uint16_t pwm_us[4], uint8_t mode, uint8_t flags, uint16_t ctrl_time_100us
) {
    uint8_t frame[UART_PROTO_FRAME_LEN];
    frame[0] = UART_PROTO_HEAD1;
    frame[1] = UART_PROTO_HEAD2;
    frame[2] = UART_PROTO_FRAME_LEN;
    frame[3] = UART_PROTO_ID_TELEMETRY;
    frame[4] = tx_cnt++;
    wr_u16(&frame[5], pwm_us[0]);
    wr_u16(&frame[7], pwm_us[1]);
    wr_u16(&frame[9], pwm_us[2]);
    wr_u16(&frame[11], pwm_us[3]);
    frame[13] = mode;
    frame[14] = flags;
    wr_u16(&frame[15], stats.last_cnt);
    wr_u16(&frame[17], ctrl_time_100us);
    tx_finalize(frame);
    tx_enqueue(frame);
}

/** @brief 组装 0x04 状态帧: 五个计数器, 状态与 flags. */
void UartProtocol_SendStatus(uint8_t state, uint8_t flags) {
    uint16_t counters[APP_COUNTER_COUNT];
    AppCounters_Snapshot(counters);

    uint8_t frame[UART_PROTO_FRAME_LEN];
    frame[0] = UART_PROTO_HEAD1;
    frame[1] = UART_PROTO_HEAD2;
    frame[2] = UART_PROTO_FRAME_LEN;
    frame[3] = UART_PROTO_ID_STATUS;
    frame[4] = status_cnt++;
    wr_u16(&frame[5], counters[APP_COUNTER_FAST]);
    wr_u16(&frame[7], counters[APP_COUNTER_SLOW]);
    wr_u16(&frame[9], counters[APP_COUNTER_SECOND]);
    wr_u16(&frame[11], counters[APP_COUNTER_TX]);
    wr_u16(&frame[13], counters[APP_COUNTER_RX]);
    frame[15] = state;
    frame[16] = flags;
    wr_u16(&frame[17], 0U);
    tx_finalize(frame);
    tx_enqueue(frame);
}

/** @brief 复制最近一帧 0x01 IMU, 从未收到时返回 0. */
uint8_t UartProtocol_GetSensor(UartProtocolSensor* out) {
    taskENTER_CRITICAL();
    *out = sensor;
    uint32_t tick = sensor.tick;
    taskEXIT_CRITICAL();
    return (tick != 0U) ? 1U : 0U;
}

/** @brief 复制最近一帧 0x06 姿态, 超时或从未收到返回 0. */
uint8_t UartProtocol_GetAttitude(UartProtocolAttitude* out) {
    uint8_t valid;
    taskENTER_CRITICAL();
    *out = attitude_frame;
    valid = (uint8_t)(have_last[0] != 0U);
    taskEXIT_CRITICAL();
    if (valid == 0U || (xTaskGetTickCount() - attitude_frame.tick) >= UART_SIM_TIMEOUT_MS) {
        return 0U;
    }
    return 1U;
}

/** @brief 复制最近一帧 0x05 位姿, 超时或从未收到返回 0. */
uint8_t UartProtocol_GetPose(UartProtocolPose* out) {
    uint8_t valid;
    taskENTER_CRITICAL();
    *out = pose;
    valid = (uint8_t)(have_last[2] != 0U);
    taskEXIT_CRITICAL();
    if (valid == 0U || (xTaskGetTickCount() - pose.tick) >= UART_SIM_TIMEOUT_MS) {
        return 0U;
    }
    return 1U;
}

/** @brief 返回最近一帧位姿的年龄, 单位 ms. */
uint32_t UartProtocol_GetPoseAgeMs(void) {
    uint32_t age;
    taskENTER_CRITICAL();
    age = xTaskGetTickCount() - pose.tick;
    taskEXIT_CRITICAL();
    return age;
}

/** @brief 复制最近一帧 0x03 指令, 从未收到时返回 0. */
uint8_t UartProtocol_GetSetpoint(UartProtocolSetpoint* out) {
    taskENTER_CRITICAL();
    *out = setpoint;
    uint32_t tick = setpoint.tick;
    taskEXIT_CRITICAL();
    return (tick != 0U) ? 1U : 0U;
}

/** @brief 返回最近一帧 IMU 的年龄; 从未收到返回 0xFFFFFFFF. */
uint32_t UartProtocol_GetSensorAgeMs(void) {
    taskENTER_CRITICAL();
    uint32_t tick = sensor.tick;
    taskEXIT_CRITICAL();
    if (tick == 0U) {
        return 0xFFFFFFFFU;
    }
    return xTaskGetTickCount() - tick;
}

/** @brief 返回最近一帧指令的年龄; 从未收到返回 0xFFFFFFFF. */
uint32_t UartProtocol_GetSetpointAgeMs(void) {
    taskENTER_CRITICAL();
    uint32_t tick = setpoint.tick;
    taskEXIT_CRITICAL();
    if (tick == 0U) {
        return 0xFFFFFFFFU;
    }
    return xTaskGetTickCount() - tick;
}

/** @brief 判断 HIL IMU 是否连续有效.
 *
 * 需要连续 3 帧 0x01 且最后一帧年龄小于 100 ms, 避免上电抖动误判.
 */
uint8_t UartProtocol_SimReady(void) {
    taskENTER_CRITICAL();
    uint32_t tick = sensor.tick;
    uint8_t streak = sensor_streak;
    taskEXIT_CRITICAL();
    if (tick == 0U || streak < UART_SIM_CONFIRM_FRAMES) {
        return 0U;
    }
    return ((xTaskGetTickCount() - tick) < UART_SIM_TIMEOUT_MS) ? 1U : 0U;
}

/** @brief 返回协议统计副本. */
UartProtocolStats UartProtocol_GetStats(void) { return stats; }

/** @brief USART6 空闲/DMA 事件: 把新增 DMA 数据搬入软件环形缓冲. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size) {
    (void)Size;
    if (huart->Instance != USART6) {
        return;
    }

    uint16_t pos = (uint16_t)(UART_RX_DMA_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx));
    if (pos == rx_old_pos) {
        return;
    }
    if (pos > rx_old_pos) {
        ring_push_range(rx_old_pos, (uint16_t)(pos - rx_old_pos));
    } else {
        ring_push_range(rx_old_pos, (uint16_t)(UART_RX_DMA_SIZE - rx_old_pos));
        ring_push_range(0U, pos);
    }
    rx_old_pos = pos;
}

/** @brief USART6 发送完成: 清总线忙标志. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
    if (huart->Instance == USART6) {
        tx_busy = 0U;
    }
}

/** @brief USART6 错误恢复: 清忙标志并重启 DMA 接收. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
    if (huart->Instance == USART6) {
        tx_busy = 0U;
        rx_old_pos = 0U;
        (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart6, rx_dma_buf, UART_RX_DMA_SIZE);
    }
}

/** @brief USART6 RX DMA 中断入口. */
void DMA2_Stream1_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_usart6_rx); }

/** @brief USART6 TX DMA 中断入口. */
void DMA2_Stream6_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_usart6_tx); }
