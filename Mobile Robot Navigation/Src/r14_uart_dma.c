#include "r14_uart_dma.h"
#include "robot_config.h"
#include "usart.h"

static uint8_t active;
static uint32_t started_ms,failures;

void R14UartTx_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();
    /* USART1_TX on DMA1 Channel 4 is fixed on STM32F103xB.
     * Byte -> byte, normal mode, memory increment, low priority, no IRQ. */
    CLEAR_BIT(USART1->CR3,USART_CR3_DMAT);
    DMA1_Channel4->CCR=0U;
    DMA1->IFCR=DMA_IFCR_CGIF4;
    DMA1_Channel4->CPAR=(uint32_t)(uintptr_t)&USART1->DR;
    DMA1_Channel4->CCR=DMA_CCR_DIR|DMA_CCR_MINC;
    /* PA10 remains an input; incoming radio data cannot affect the robot. */
    CLEAR_BIT(USART1->CR1,USART_CR1_RE);
    active=0U;
    failures=0U;
}

uint8_t R14UartTx_Ready(uint32_t now)
{
    if(!active)return 1U;
    const uint32_t flags=DMA1->ISR;
    const uint8_t failed=(uint8_t)((flags&DMA_ISR_TEIF4)!=0U);
    const uint8_t complete=(uint8_t)((flags&DMA_ISR_TCIF4)!=0U);
    if(!failed && !complete &&
       (uint32_t)(now-started_ms)<ROBOT_R14_BT_TX_TIMEOUT_MS)return 0U;
    CLEAR_BIT(USART1->CR3,USART_CR3_DMAT);
    CLEAR_BIT(DMA1_Channel4->CCR,DMA_CCR_EN);
    DMA1->IFCR=DMA_IFCR_CGIF4;
    if(failed || !complete)failures++;
    active=0U;
    return 1U;
}

void R14UartTx_Start(const uint8_t *data,uint16_t length,uint32_t now)
{
    /* The producer retains data unchanged until Ready reports completion. */
    if(active || length==0U)return;
    DMA1->IFCR=DMA_IFCR_CGIF4;
    DMA1_Channel4->CMAR=(uint32_t)(uintptr_t)data;
    DMA1_Channel4->CNDTR=length;
    started_ms=now;
    active=1U;
    __DMB();
    SET_BIT(DMA1_Channel4->CCR,DMA_CCR_EN);
    SET_BIT(USART1->CR3,USART_CR3_DMAT);
}

uint32_t R14UartTx_Failures(void){return failures;}
