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

#include "ti_msp_dl_config.h"
#include "delay.h"
#include "oled.h"
#include <stdio.h>
#include "uart.h"
#include "key.h"
#include "motor.h"
#include "huidu.h"

/* 1 = 串口最小测试，0 = 正常整车程序 */
#define UART_MIN_TEST  0

/* 死区测试：1 = 开环占空比爬坡，0 = 正常 */
#define DEADZONE_TEST  0
#define DZ_DIR         1   /* 1 正转，2 反转 */

int status = 0;
extern float target_speed_1;
extern float  target_speed_2;//声明不可定义数据，只可以在下面定义，extern是声明的意思，声明在别的文件中定义过了
extern volatile uint16_t huidu_value[];
extern float speed_1, speed_2;
extern float PWM_1_duty, PWM_2_duty;
extern volatile uint8_t  g_track_state;
extern volatile uint16_t g_cross_count;
extern volatile int32_t  enc_total_1, enc_total_2;



int main(void)
{
    SYSCFG_DL_init();

    /* ===== 串口最小测试（隔离排查）=====
     * 1 = 只发 HELLO，判断是代码问题还是硬件问题
     * 0 = 正常运行整车程序
     */
#if UART_MIN_TEST
    while (1)
    {
        UART_send_string(debug_INST, "HELLO\n");
        delay_ms(500);
    }
#endif

#if DEADZONE_TEST
    /* ===== 开环占空比爬坡：找电机起转的最小占空比 ===== */
    {
        static char dz_buf[32];
        /* 测试模式跳过了 motor_init，需要手动开 STBY 和 PWM 定时器 */
        DL_GPIO_setPins(DC_MOTOR_STBY_PORT, DC_MOTOR_STBY_PIN);
        DL_Timer_startCounter(PWMAB_INST);
        motor_set_direction(1, DZ_DIR);
        motor_set_direction(2, DZ_DIR);
        for (uint16_t d = 0; d <= 400; d += 25)
        {
            motor_set_duty(1, d);
            motor_set_duty(2, d);
            sprintf(dz_buf, "D:%d\n", (int)d);
            UART_send_string(debug_INST, dz_buf);
            delay_ms(1000);
        }
        while (1) { delay_ms(1000); }
    }
#endif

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
    static char telem_buf[96];   /* static: 放到静态区，省 96 字节栈 */

    UART_send_string(debug_INST, "BOOT V3\n");

    while (1) {
        /* 第一行：8 位灰度（和 alcar.3 能打印的写法一致） */
        sprintf(telem_buf, "%d%d%d%d%d%d%d%d\n",
                huidu_value[0], huidu_value[1], huidu_value[2], huidu_value[3],
                huidu_value[4], huidu_value[5], huidu_value[6], huidu_value[7]);
        UART_send_string(debug_INST, telem_buf);

        /* 第二行：目标 / 实际 / PWM / 状态 / 十字计数（参数少，单独一行） */
        sprintf(telem_buf, "T:%d,%d S:%d,%d P:%d,%d ST:%d C:%d\n",
                (int)target_speed_1, (int)target_speed_2,
                (int)speed_1, (int)speed_2,
                (int)PWM_1_duty, (int)PWM_2_duty,
                (int)g_track_state, (int)g_cross_count);
        UART_send_string(debug_INST, telem_buf);

        /* 第三行：编码器累计计数（标定用，不清零） */
        sprintf(telem_buf, "E:%d,%d\n", (int)enc_total_1, (int)enc_total_2);
        UART_send_string(debug_INST, telem_buf);

        delay_ms(500);
    }
}
