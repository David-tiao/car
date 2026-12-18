/* Compile the original firmware C files separately. No hardware libraries. */
#include "stm32f4xx_hal.h"
#include "Motor.h"
#include "bsp_servo.h"
#include <string.h>

uint32_t sil_ms;
uint32_t sil_primask;
TIM_TypeDef sil_tim8;
static TIM_TypeDef servo_timer;
TIM_HandleTypeDef htim8={&sil_tim8,{0,0}};
TIM_HandleTypeDef htim12={&servo_timer,{0,0}};
static TIM_TypeDef pwm[4][2],enc[4];
static TIM_HandleTypeDef hp[4][2],he[4];
static Motor_t motors[4];
static const int8_t md[4]={1,1,-1,-1},ed[4]={1,-1,1,-1};
static const uint32_t arr[4]={4199,4199,8399,8399};

void sil_reset(void){
    unsigned i;
    sil_ms=0;sil_primask=0;
    memset(pwm,0,sizeof pwm);memset(enc,0,sizeof enc);
    memset(&servo_timer,0,sizeof servo_timer);memset(&sil_tim8,0,sizeof sil_tim8);
    for(i=0;i<4;i++){
        hp[i][0].Instance=&pwm[i][0];hp[i][1].Instance=&pwm[i][1];he[i].Instance=&enc[i];
        Motor_Init(&motors[i],&hp[i][0],TIM_CHANNEL_1,arr[i],&hp[i][1],TIM_CHANNEL_1,arr[i],
                   &he[i],2.5f,1.60f,0.0f,md[i],ed[i]);
    }
    Servo_Init();
    Servo_SetProfile(SERVO_1,720.0f,1000.0f);
}
/* ABI output: [4 physical signed duty, 4 filtered pps, 4 ramped target,
 * 4 CCR1, 4 CCR2, servo commanded deg, servo target deg, servo CCR us].
 * PWM timer identities simplified to independent register slots; ARR and sign retained. */
void sil_tick(const uint16_t counts[4],const float targets[4],float servo_deg,float out[23]){
    unsigned i;
    ++sil_ms;
    for(i=0;i<4;i++){
        enc[i].CNT=counts[i];
        Motor_Update(&motors[i],.001f);
    }
    /* Same order as firmware TIM6: motor tick then 10 ms chassis target update. */
    if(sil_ms%10u==0u)for(i=0;i<4;i++)Motor_SetTargetSpeed(&motors[i],targets[i]);
    Servo_SetAngle(SERVO_1,servo_deg);
    Servo_Poll();
    for(i=0;i<4;i++){
        float a=(float)pwm[i][0].CCR[0],b=(float)pwm[i][1].CCR[0];
        out[i]=(a-b)/(float)arr[i]*(float)md[i];
        out[4+i]=motors[i].actual_speed;out[8+i]=motors[i].target_speed;
        out[12+i]=a;out[16+i]=b;
    }
    out[20]=Servo_GetAngle(SERVO_1);out[21]=Servo_GetTarget(SERVO_1);
    out[22]=(float)servo_timer.CCR[TIM_CHANNEL_1];
}
