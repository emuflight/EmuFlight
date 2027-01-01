/*
 * This file is part of EmuFlight. It is derived from Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdio.h>
#include <stdint.h>

#define USE_PARAMETER_GROUPS

#define U_ID_0 0
#define U_ID_1 1
#define U_ID_2 2

#define NOINLINE
#define GCC_OPTIMIZE_SIZE
#define FAST_CODE
#define FAST_CODE_NOINLINE
#define FAST_CODE_PREF
#define COLD_CODE_NOINLINE
#define FAST_IRQ_HANDLER
#define FAST_RAM_ZERO_INIT
#define FAST_RAM
#define DMA_DATA_ZERO_INIT
#define DMA_DATA
#define STATIC_DMA_DATA_AUTO        static

#define PID_PROFILE_COUNT 3
#define USE_MAG
#define USE_BARO
#define USE_GPS
#define USE_DASHBOARD
#define USE_TELEMETRY
#define USE_LED_STRIP
#define USE_TRANSPONDER

typedef enum {
    Mode_TEST = 0x0,
    Mode_Out_PP = 0x10
} GPIO_Mode;

typedef enum {RESET = 0, SET = !RESET} FlagStatus, ITStatus;
typedef enum {DISABLE = 0, ENABLE = !DISABLE} FunctionalState;
typedef enum {TEST_IRQ = 0 } IRQn_Type;
typedef enum {
    EXTI_Trigger_Rising = 0x08,
    EXTI_Trigger_Falling = 0x0C,
    EXTI_Trigger_Rising_Falling = 0x10
} EXTITrigger_TypeDef;

typedef struct {
    void *test;
} GPIO_TypeDef;

typedef struct {
    void* test;
} TIM_TypeDef;

typedef struct {
    void* test;
    uint16_t TIM_OCMode;
    uint16_t TIM_OutputState;
    uint16_t TIM_OutputNState;
    uint32_t TIM_Pulse;
    uint16_t TIM_OCPolarity;
    uint16_t TIM_OCNPolarity;
    uint16_t TIM_OCIdleState;
    uint16_t TIM_OCNIdleState;
} TIM_OCInitTypeDef;

#define TIM_OCMode_PWM1 0x0060
#define TIM_OutputState_Enable 0x0001
#define TIM_OutputNState_Enable 0x0004
#define TIM_OCPolarity_High 0x0000
#define TIM_OCPolarity_Low 0x0002
#define TIM_OCNPolarity_High 0x0000
#define TIM_OCNPolarity_Low 0x0008
#define TIM_OCIdleState_Set 0x0100
#define TIM_OCNIdleState_Reset 0x0000
#define TIM_OCPreload_Enable 0x0008

void TIM_OCStructInit(TIM_OCInitTypeDef *init);
void TIM_Cmd(TIM_TypeDef *tim, FunctionalState state);
void TIM_CtrlPWMOutputs(TIM_TypeDef *tim, FunctionalState state);

#ifdef UNIT_TEST_DMA_FLAG_REGS
// Plain-RAM stand-in for the DMA status/clear registers, so a test can read back what a macro wrote.
typedef struct {
    uint32_t LISR;
    uint32_t HISR;
    uint32_t LIFCR;
    uint32_t HIFCR;
    uint32_t ISR;
    uint32_t IFCR;
} DMA_TypeDef;
#else
typedef struct {
    void* test;
} DMA_TypeDef;
#endif

typedef struct {
    void* test;
} DMA_Channel_TypeDef;

typedef struct {
    void* test;
} DMA_Stream_TypeDef;

uint8_t DMA_GetFlagStatus(void *);
void DMA_Cmd(DMA_Channel_TypeDef*, FunctionalState );
void DMA_ClearFlag(uint32_t);
void SCB_InvalidateDCache_by_Addr(uint32_t *addr, int32_t dsize);

typedef struct {
    void* test;
} SPI_TypeDef;

typedef struct {
    void* test;
} USART_TypeDef;

typedef struct {
    void *test;
} I2C_TypeDef;

typedef struct {
    void* test;
} ADC_TypeDef;

#define WS2811_DMA_TC_FLAG (void *)1
#define WS2811_DMA_HANDLER_IDENTIFER 0
#define NVIC_PriorityGroup_2 0x500

// StdPeriph register-level surface for compiling a real dma_stm32f4xx.c under UNIT_TEST.
// Opt-in only (see dma_stm32f4xx_unittest_DEFINES) so other tests are unaffected.
#ifdef UNIT_TEST_DMA_REGISTER_MOCKS
typedef struct {
    IRQn_Type       NVIC_IRQChannel;
    uint8_t         NVIC_IRQChannelPreemptionPriority;
    uint8_t         NVIC_IRQChannelSubPriority;
    FunctionalState NVIC_IRQChannelCmd;
} NVIC_InitTypeDef;

void NVIC_Init(NVIC_InitTypeDef *initStruct);
void RCC_AHB1PeriphClockCmd(uint32_t periph, FunctionalState state);

#define RCC_AHB1Periph_DMA1 ((uint32_t)0x00000001)
#define RCC_AHB1Periph_DMA2 ((uint32_t)0x00000002)
#endif

#include "target.h"

#include "target/common_defaults_post.h"
