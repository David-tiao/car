/* Host-only register stubs; never include in target firmware. */
#ifndef CAR_SIL_HAL_H
#define CAR_SIL_HAL_H
#include <stdint.h>
typedef struct { uint32_t CNT,CCR[4],CCR2,CCMR1,CCER,DIER,CR1,EGR; } TIM_TypeDef;
typedef struct { uint32_t Prescaler,Period; } TIM_InitTypeDef;
typedef struct { TIM_TypeDef *Instance; TIM_InitTypeDef Init; } TIM_HandleTypeDef;
typedef struct { uint32_t Pin,Mode,Speed,Pull; } GPIO_InitTypeDef;
typedef int GPIO_PinState;
extern TIM_TypeDef sil_tim8;
extern uint32_t sil_ms;
extern uint32_t sil_primask;
#define TIM8 (&sil_tim8)
#define TIM_CHANNEL_1 0u
#define TIM_CHANNEL_2 1u
#define TIM_CHANNEL_3 2u
#define TIM_CHANNEL_4 3u
#define TIM_CCMR1_OC2M 0x7000u
#define TIM_OCMODE_TIMING 0u
#define TIM_CCER_CC2E 0x10u
#define TIM_DIER_CC2IE 4u
#define TIM_CR1_CEN 1u
#define TIM_EGR_UG 1u
#define TIM_FLAG_UPDATE 1u
#define GPIOC ((void*)0)
#define GPIO_PIN_7 128u
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
#define GPIO_MODE_OUTPUT_PP 1u
#define GPIO_NOPULL 0u
#define GPIO_SPEED_FREQ_LOW 0u
#define MODIFY_REG(r,c,s) ((r)=((r)&~(c))|(s))
#define CLEAR_BIT(r,b) ((r)&=~(b))
#define SET_BIT(r,b) ((r)|=(b))
#define __HAL_TIM_GET_COUNTER(h) ((h)->Instance->CNT)
#define __HAL_TIM_SET_COMPARE(h,c,v) ((h)->Instance->CCR[(c)]=(v))
#define __HAL_TIM_SET_PRESCALER(h,v) ((h)->Init.Prescaler=(v))
#define __HAL_TIM_SET_AUTORELOAD(h,v) ((h)->Init.Period=(v))
#define __HAL_TIM_DISABLE(h) ((void)(h))
#define __HAL_TIM_ENABLE(h) ((void)(h))
#define __HAL_TIM_CLEAR_FLAG(h,f) ((void)(h),(void)(f))
#define __HAL_RCC_GPIOC_CLK_ENABLE() ((void)0)
static inline uint32_t HAL_GetTick(void){return sil_ms;}
/* Single-thread host fixture: model the saved mask value, not actual interrupts. */
static inline uint32_t __get_PRIMASK(void){return sil_primask;}
static inline void __disable_irq(void){sil_primask=1u;}
static inline void __enable_irq(void){sil_primask=0u;}
static inline void __set_PRIMASK(uint32_t value){sil_primask=value&1u;}
static inline int HAL_TIM_PWM_Start(TIM_HandleTypeDef*h,uint32_t c){(void)h;(void)c;return 0;}
static inline int HAL_TIM_PWM_Stop(TIM_HandleTypeDef*h,uint32_t c){(void)h;(void)c;return 0;}
static inline int HAL_TIM_Encoder_Start(TIM_HandleTypeDef*h,uint32_t c){(void)h;(void)c;return 0;}
static inline void HAL_GPIO_WritePin(void*p,uint32_t n,GPIO_PinState s){(void)p;(void)n;(void)s;}
static inline void HAL_GPIO_Init(void*p,GPIO_InitTypeDef*g){(void)p;(void)g;}
#endif
