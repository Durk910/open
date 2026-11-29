#include "motor.h"

void motor_init(uint8_t motor_id)//电机初始化函数
{
    DL_GPIO_setPins(DC_MOTOR_STBY_PORT, DC_MOTOR_STBY_PIN);
    if(motor_id == 1){
        DL_Timer_startCounter(PWMAB_INST);
        DL_GPIO_clearPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
        DL_GPIO_clearPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWMAB_INST, 0, GPIO_PWMAB_C0_IDX);
    }
    else if(motor_id == 2){
        // DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
        // DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
    }
    DL_Timer_startCounter(MOTOR_PID_INST);
    NVIC_EnableIRQ(MOTOR_PID_INST_INT_IRQN);
}

void motor_set_duty(uint8_t motor_id, uint32_t duty)//设置电机占空比函数
{
    if(duty > 4000){
        duty = 4000;
    }
    if(motor_id == 1){
        DL_Timer_setCaptureCompareValue(PWMAB_INST, duty, GPIO_PWMAB_C0_IDX);
    }
    else if(motor_id == 2){
        // DL_Timer_setCaptureCompareValue(PWMB_INST, speed, GPIO_PWMB_C0_IDX);
    }
}

// direction: 0 停止，1 正转，2 反转
void motor_set_direction(uint8_t motor_id, uint8_t direction)
{
    if(motor_id == 1){
        if(direction == 0){
            DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
        else if(direction == 1){
            DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_clearPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
        else if(direction == 2){
            DL_GPIO_clearPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
    }
    else if(motor_id == 2){
        // if(direction == 0){
        //     DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
        //     DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        // }
        // else if(direction == 1){
        //     DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
        //     DL_GPIO_clearPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        // }
        // else if(direction == 2){
        //     DL_GPIO_clearPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
        //     DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        // }
    }
}


extern uint32_t counter_1_A;
float speed_1 = 0;
float speed_2 = 0;

void calculate_speed(uint8_t motor_id)//计算速度函数
{
    if (motor_id == 1) {
        speed_1 = (float)counter_1_A / MOTOR_BIANMAQI * PI * MOTOR_WHEEL_D * 20; // 轮速 mm/s
        counter_1_A = 0;             // 计算完速度后清零计数器
    }
    if (motor_id == 2) {
        // speed_2 = (float)counter_1_B / MOTOR_BIANMAQI * PI * MOTOR_WHEEL_D * 20; // 轮速 mm/s
        // counter_1_B = 0; // 计算完速度后清零计数器
    }
}
 
float Kp = 0.5;
float Ki = 0.4;

uint16_t PWN_1_duty = 0;  //电机1的PWM占空比
float target_speed_1 = 0;
//float target_speed_2 = 0;
float last_error_1 = 0;   //上次误差
float current_error_1 = 0;//当前误差

//增量pid公式
void motor_PID_control(uint8_t motor_id)
{
    float error;
    if (motor_id == 1)
     {  
        error = target_speed_1 - speed_1;
    //current_error_1 = target_speed_1 - speed_1;
        current_error_1 = error;
        PWN_1_duty += (uint16_t)(Kp * (current_error_1-last_error_1) + Ki * (current_error_1));
        last_error_1 = current_error_1;
        motor_set_duty(motor_id, PWN_1_duty);

      /*  if (PWN_1_duty > 4000) {
            PWN_1_duty = 4000;
        } else if (PWN_1_duty < 0) {
            PWN_1_duty = 0;
        }
      */
    }
    else if (motor_id == 2) {
        // Similar PID control logic for motor 2 can be implemented here
    }
}



void MOTOR_PID_INST_IRQHandler()
{
    switch (DL_Timer_getPendingInterrupt(MOTOR_PID_INST))
    {
    case DL_TIMER_IIDX_LOAD:
        calculate_speed(1);
        break;
    // case DL_TIMER_IIDX_COMPARE_0:
    //     status = (status + 3 -1) % 3;
    //     /* code */
    //     break;
    
    default:
        break;
    }
}



