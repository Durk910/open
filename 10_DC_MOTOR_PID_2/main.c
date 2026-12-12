/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
//1111
#include "ti_msp_dl_config.h"
#include "delay.h"
#include "oled.h"
#include <stdio.h>
#include "uart.h"
#include "key.h"
#include "motor.h"
#include "huidu.h"

int status = 0;
extern float target_speed_1;
extern float  target_speed_2;//声明不可定义数据，只可以在下面定义，extern是声明的意思，声明在别的文件中定义过了
extern volatile uint16_t huidu_value[];
extern float speed_1, speed_2;
extern float PWM_1_duty, PWM_2_duty;
extern volatile uint8_t  g_track_state;
extern volatile uint16_t g_cross_count;



int main(void)
{
    SYSCFG_DL_init();

    /* ===== 隔离测试开始：OLED 初始化暂时关闭 =====
     * 目的：排除 OLED 的 I2C 等待卡死，导致主循环进不去、串口无输出。
     * 恢复：调试完成后，把下面四行的注释取消即可。
     */
    // OLED_Init();
    // OLED_ColorTurn(0);//0正常显示，1 反色显示
    // OLED_DisplayTurn(0);//0正常显示 1 屏幕翻转显示
    // OLED_Clear();
    /* ===== 隔离测试结束 ===== */


    /* ---- 中断优先级：数值越小越高（Cortex-M0+ 只有 0~3 四级）----
     * PID 定时器 = 0：10ms 控制周期是测速公式的分母，不能被拖长
     * 编码器 GPIO = 1：边沿间隔约 300us 以上，等几十 us 不会丢计数
     * 2/3 留给以后的视觉串口、杂项任务
     */
    NVIC_SetPriority(MOTOR_PID_INST_INT_IRQN, 0);
    NVIC_SetPriority(DC_MOTOR_GPIOA_INT_IRQN, 1);
    NVIC_SetPriority(GPIO_MULTIPLE_GPIOB_INT_IRQN, 1);

    
    // NVIC_EnableIRQ(PRINT_INST_INT_IRQN);
    //NVIC_EnableIRQ(KEY_INT_IRQN);
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN);
    NVIC_EnableIRQ( DC_MOTOR_GPIOA_INT_IRQN);
    DL_ADC12_enableConversions(xuanniu_INST);
    DL_Timer_startCounter(SERVO_INST);
    DL_Timer_setCaptureCompareValue(SERVO_INST, 50, GPIO_SERVO_C1_IDX);
    motor_init(1);
    //motor_set_duty(1, 2000);

    target_speed_1 = 0; // 设置目标速度为0mm/s
    target_speed_2 = 0; // 设置目标速度为0 mm/s
    char telem_buf[96];
    uint16_t telem_cnt = 0;

    UART_send_string(debug_INST, "BOOT V3\n");

    while (1) {
        /* 每 200ms 输出一行遥测：灰度 / 目标 / 实际 / PWM / 状态 / 十字计数 */
        if (++telem_cnt >= 2)
        {
            telem_cnt = 0;
            sprintf(telem_buf,
                    "G:%d%d%d%d%d%d%d%d T:%d,%d S:%d,%d P:%d,%d ST:%d C:%d\n",
                    huidu_value[0], huidu_value[1], huidu_value[2], huidu_value[3],
                    huidu_value[4], huidu_value[5], huidu_value[6], huidu_value[7],
                    (int)target_speed_1, (int)target_speed_2,
                    (int)speed_1, (int)speed_2,
                    (int)PWM_1_duty, (int)PWM_2_duty,
                    (int)g_track_state, (int)g_cross_count);
            UART_send_string(debug_INST, telem_buf);
        }
        delay_ms(100);
       // motor_set_direction(1, 1);
       // motor_set_direction(2, 1);
      //  motor_set_direction(1, 1);
      //delay_ms(1000);
      //  motor_set_direction(1, 1);
        

        
        
        
        
        // // 通知ADC开始采样
        // DL_ADC12_startConversion(xuanniu_INST);

        // //等Adc采样完
        // delay_ms(10);

        // // 获取ADC采样结果
        // uint16_t adc_result = DL_ADC12_getMemResult(xuanniu_INST, xuanniu_ADCMEM_0);
        // float_t adc_value = adc_result * xuanniu_ADCMEM_0_REF_VOLTAGE_V / 4096.0; // Assuming 12-bit ADC resolution
        
        // char oled_str[50];
        // sprintf(oled_str, "ADC: %.2f V", adc_value);
        // OLED_ShowString(0, 32, (u8 *)oled_str, 16);
        // OLED_Refresh();
        

        // if(status == 0){
        //     OLED_Clear();
        //     OLED_ShowString(0, 0, (u8 *)"status: 0", 16);
        //     OLED_Refresh();
        // } 
        // else if(status == 1){
        //     OLED_Clear();
        //     OLED_ShowString(0, 0, (u8 *)"status: 1", 16);
        //     OLED_Refresh();
        // }
        // else if(status == 2){
        //     OLED_Clear();
        //     OLED_ShowString(0, 0, (u8 *)"status: 2", 16);
        //     OLED_Refresh();
        // }
        

        // Toggle the LED every 500 ms
        // char oled_str[50];
        // int int_a = 20;
        // sprintf(oled_str, "Integer: %d", int_a);
        // OLED_ShowString(0, 46, (u8 *)oled_str, 16);
        // OLED_Refresh();
        

        // OLED_ShowString(0, 0, (u8 *)"Hello, TI!", 16);
        // OLED_Refresh();
        // delay_ms(500);
        // DL_GPIO_clearPins(LED_PORT, LED_LED0_PIN);
        // DL_GPIO_clearPins(LED_PORT, LED_LED1_PIN);
        // delay_ms(500);
        // DL_GPIO_setPins(LED_PORT, LED_LED0_PIN);
        // DL_GPIO_setPins(LED_PORT, LED_LED1_PIN);
        // UART_send_string(PRINT_INST, "hello, ti!\n");
    }
}
