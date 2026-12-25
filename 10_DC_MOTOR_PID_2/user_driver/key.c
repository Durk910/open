#include "key.h"
extern int status;

uint8_t get_key_state(uint32_t key) {
    uint32_t high_bits = DL_GPIO_readPins(KEY_PORT, key); //0x00000040 0b01000000 PB6 0~31
    if((high_bits & key) != 0) return 1;
    else return 0;
}

volatile int32_t counter_1_A = 0;
volatile int32_t counter_2_A = 0;

/* 累计计数：不清零，用于标定每圈脉冲数（M1） */
volatile int32_t enc_total_1 = 0;
volatile int32_t enc_total_2 = 0;

void GROUP1_IRQHandler()
{
    switch (DL_GPIO_getPendingInterrupt(GPIOB))
    {
    case KEY_KEY9_IIDX:
        /* code */
        status = (status + 1) % 3;
        break;
    case KEY_KEY10_IIDX:
        status = (status + 3 -1) % 3;
        /* code */
        break;
    case DC_MOTOR_BA_IIDX:
        /* A 相上升沿时读 B 相电平判方向 */
        if (DL_GPIO_readPins(DC_MOTOR_BB_PORT, DC_MOTOR_BB_PIN) & DC_MOTOR_BB_PIN)
        {
            counter_2_A++; enc_total_2++;
        }
        else
        {
            counter_2_A--; enc_total_2--;
        }
        break;

    default:
        break;
    }

    switch (DL_GPIO_getPendingInterrupt(GPIOA))//上升沿中断，中断一次a++，在另一个定时器记录规定时间内a的次数，计算速度，两个定时器
    {
    case DC_MOTOR_AA_IIDX:
        /* A 相上升沿时读 B 相电平判方向 */
        if (DL_GPIO_readPins(DC_MOTOR_AB_PORT, DC_MOTOR_AB_PIN) & DC_MOTOR_AB_PIN)
        {
            counter_1_A++; enc_total_1++;
        }
        else
        {
            counter_1_A--; enc_total_1--;
        }
        break;
    
    default:
        break;
    }

}



