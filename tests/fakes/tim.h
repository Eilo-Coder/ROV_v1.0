#pragma once
#include <stdint.h>
#include <stddef.h>
typedef struct DMA DMA_HandleTypeDef;
struct DMA {
    void *Parent;
    int State;
    void (*XferCpltCallback)(DMA_HandleTypeDef *);
    void (*XferErrorCallback)(DMA_HandleTypeDef *);
};
typedef struct { uint32_t CCR1, CCR2, CCR3, CCR4, EGR, DIER; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; DMA_HandleTypeDef *hdma[4]; } TIM_HandleTypeDef;
static TIM_TypeDef regs[2];
static TIM_HandleTypeDef htim1 = {.Instance=regs}, htim3 = {.Instance=regs+1};
enum { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4 };
enum { TIM_DMA_ID_CC1, TIM_DMA_ID_CC2, TIM_DMA_ID_CC3, TIM_DMA_ID_CC4 };
enum { TIM_DMA_CC1=1, TIM_DMA_CC2=2, TIM_DMA_CC3=4, TIM_DMA_CC4=8 };
#define HAL_DMA_STATE_READY 1
#define HAL_OK 0
#define TIM_EGR_UG 1
#define __HAL_TIM_DISABLE_DMA(t,f) ((t)->Instance->DIER &= ~(f))
#define __HAL_TIM_ENABLE_DMA(t,f) ((t)->Instance->DIER |= (f))
#define __HAL_TIM_SET_PRESCALER(t,v) ((void)(v))
#define __HAL_TIM_SET_AUTORELOAD(t,v) ((void)(v))
#define __HAL_TIM_SET_COMPARE(t,c,v) ((void)(t))
#define __HAL_TIM_CLEAR_FLAG(t,f) ((void)(t))
#define HAL_TIM_Base_Stop_IT(t) ((void)(t))
#define HAL_TIM_PWM_Start(t,c) ((void)(t),0)
#define __DMB() ((void)0)
#define HAL_GetTick() (0U)
static int starts, fail_start, aborts;
#define HAL_DMA_Abort(h) ((void)(h), ++aborts)
#define HAL_DMA_Start_IT(h,b,r,n) ((void)(h), (void)(b), (void)(r), ++starts == fail_start)
