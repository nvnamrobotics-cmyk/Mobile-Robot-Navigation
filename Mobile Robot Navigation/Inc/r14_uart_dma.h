#ifndef R14_UART_DMA_H
#define R14_UART_DMA_H
#include <stdint.h>

/* USART1 TX DMA channel 4, single transfer, no waits/interrupts. */
void R14UartTx_Init(void);
uint8_t R14UartTx_Ready(uint32_t now);
void R14UartTx_Start(const uint8_t *data,uint16_t length,uint32_t now);
uint32_t R14UartTx_Failures(void);
#endif
