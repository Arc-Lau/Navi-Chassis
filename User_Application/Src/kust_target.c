#if NAVI_KUST_TARGET
#include "bsp.h"
#include "../kust_target.h"
#include "../../../KUST-Target-Car/chassis/User_Drives/target_protocol.h"

#define YAW_TIMEOUT_MS 15U

static volatile uint16_t origin, latest;
static volatile uint32_t feedback_ms;
static volatile uint8_t synced;

// Called only for validated CAN1 Yaw feedback. Keep the zero across dropouts.
void KustTarget_OnYaw(uint16_t encoder, uint32_t now) {
    if (encoder >= 8192U) return;
    if (!synced) {
        origin = encoder;
        synced = 1;
    }
    latest = encoder;
    feedback_ms = now;
}

void KustTarget_Loop(void) {
    static uint8_t frame[KT_LEN]; // DMA owns the buffer until TX is ready again.
    static uint16_t seq;
    static uint32_t last_tx;
    static uint8_t sent;

    const uint32_t now = HAL_GetTick();
    if (!synced || (sent && now - last_tx < KT_SAMPLE_MS)) return;
    UART_DRIVES *uart = &user_debug_uart;
    if (uart->huart->gState != HAL_UART_STATE_READY || uart->status != UART_IDLE ||
        !Queue_IsEmpty(&uart->tx_queue)) return;

    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t sample = feedback_ms;
    const uint16_t encoder = latest;
    __set_PRIMASK(mask);
    if (now - sample > YAW_TIMEOUT_MS) return;

    // Chassis relative to gimbal is the inverse of the GM6020 encoder.
    const uint32_t counts = (origin + 8192U - encoder) % 8192U;
    const uint16_t angle = (counts * 36000U + 4096U) / 8192U;
    kt_pack(frame, KT_ANGLE, seq, now, angle, 0);
    if (HAL_UART_Transmit_DMA(uart->huart, frame, KT_LEN) == HAL_OK) {
        ++seq;
        last_tx = now;
        sent = 1;
    }
}
#endif
