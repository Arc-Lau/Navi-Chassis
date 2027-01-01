#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#define NAVI_KUST_TARGET 1
#define USER_BSP_H
enum { UART_IDLE, HAL_UART_STATE_READY = 1, HAL_OK = 0 };
typedef struct { int gState; } Port;
typedef struct { Port *huart; int status, tx_queue; } UART_DRIVES;
static Port port = {1};
static UART_DRIVES user_debug_uart = {&port, 0, 0};
static uint32_t tick;
static unsigned transmissions;
static int fail;
static uint8_t dma[16];
static uint8_t *active;
static uint32_t HAL_GetTick(void) { return tick; }
static int Queue_IsEmpty(const int *q) { return !*q; }
static int __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t mask) { assert(!mask); }
static int HAL_UART_Transmit_DMA(Port *p, uint8_t *data, int len) {
    assert(p == &port && len == 16);
    if (fail) return 1;
    active = data;
    memcpy(dma, data, sizeof dma);
    ++transmissions;
    return HAL_OK;
}
#include "../User_Application/Src/kust_target.c"

static void check(uint32_t ms, unsigned count) {
    tick = ms;
    KustTarget_Loop();
    assert(transmissions == count);
    if (count) {
        assert(kt_valid(dma, KT_ANGLE));
        assert(kt_u16(dma + 4) == count - 1);
    }
}

int main(void) {
    check(0, 0);
    KustTarget_OnYaw(8192, 0);
    check(0, 0);
    KustTarget_OnYaw(100, 0);
    check(0, 1);
    assert(kt_u16(dma + 10) == 0);
    KustTarget_OnYaw(6244, 2);
    check(4, 1);
    check(5, 2);
    assert(kt_u16(dma + 10) == 9000);
    port.gState = 0;
    KustTarget_OnYaw(2148, 9);
    check(10, 2);
    assert(memcmp(active, dma, sizeof dma) == 0);
    assert(kt_u16(dma + 10) == 9000);
    port.gState = 1;
    user_debug_uart.tx_queue = 1;
    check(11, 2);
    user_debug_uart.tx_queue = 0;
    fail = 1;
    check(12, 2);
    fail = 0;
    check(13, 3);
    assert(kt_u16(dma + 10) == 27000);
    check(25, 3);
    KustTarget_OnYaw(100, UINT32_MAX - 2);
    check(UINT32_MAX - 2, 4);
    assert(kt_u16(dma + 10) == 0);
    check(1, 4);
    check(2, 5);
    puts("KUST telemetry tests passed");
}
