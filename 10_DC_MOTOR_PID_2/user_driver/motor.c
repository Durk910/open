#include "motor.h"
#include "huidu.h"

void motor_init(uint8_t motor_id)//电机初始化函数
{
    DL_GPIO_setPins(DC_MOTOR_STBY_PORT, DC_MOTOR_STBY_PIN);
    if(motor_id == 1)
    {
       // DL_Timer_startCounter(PWMAB_INST);
        DL_GPIO_clearPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
        DL_GPIO_clearPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWMAB_INST, 0, GPIO_PWMAB_C0_IDX);
    }

    else if(motor_id == 2)
    {
        // DL_Timer_startCounter(PWMAB_INST);
         DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
         DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
         DL_Timer_setCaptureCompareValue(PWMAB_INST, 0, GPIO_PWMAB_C1_IDX);
    }
    DL_Timer_startCounter(PWMAB_INST);    //启动PWM定时器，输入PWM方波，上升沿中断
    DL_Timer_startCounter(MOTOR_PID_INST);//启动PID定时器,确定一个周期的时间，记录这个时间内pwm方波的个数
    NVIC_EnableIRQ(MOTOR_PID_INST_INT_IRQN);
}

float limit_duty(float duty)//限制电机占空比函数（双向）
{
    if(duty > 4000.0f)
    {
        duty = 4000.0f;
    }
    else if(duty < 0.0f)
    {
        duty = 0.0f;
    }
    return duty;
}

/* 死区补偿：实测 M4 后填写；0 = 不启用 */
#define MOTOR_DUTY_DZ  400.0f

void motor_set_duty(uint8_t motor_id, uint32_t duty)//设置电机占空比函数
{
    float duty_f = limit_duty((float)duty);

    /* 死区补偿：非 0 且小于死区时抬到死区下限（0 保持 0 = 真停） */
    if (duty_f > 0.0f && duty_f < MOTOR_DUTY_DZ)
    {
        duty_f = MOTOR_DUTY_DZ;
    }

    duty = (uint32_t)duty_f;
    if(motor_id == 1){
        DL_Timer_setCaptureCompareValue(PWMAB_INST, duty, GPIO_PWMAB_C0_IDX);
    }
    else if(motor_id == 2){
         DL_Timer_setCaptureCompareValue(PWMAB_INST, duty, GPIO_PWMAB_C1_IDX);
    }
}

// direction: 0 停止，1 正转，2 反转
void motor_set_direction(uint8_t motor_id, uint8_t direction)
{
    if(motor_id == 1)
    {
        if(direction == 0)
        {
            DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
        else if(direction == 1)
        {
            DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_clearPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
        else if(direction == 2)
        {
            DL_GPIO_clearPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
    }
    else if(motor_id == 2)
    {
         if(direction == 0)
         {
             DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
             DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
         }
         else if(direction == 1)
         {
             DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
             DL_GPIO_clearPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
         }
         else if(direction == 2)
         {
             DL_GPIO_clearPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
             DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
         }
    }
}


extern volatile int32_t counter_1_A;
float speed_1 = 0;

extern volatile int32_t counter_2_A;
float speed_2 = 0;

void calculate_speed(uint8_t motor_id)//计算速度函数
{
    int32_t cnt;
    uint32_t primask;

    if (motor_id == 1) {
        primask = __get_PRIMASK();
        __disable_irq();
        cnt = counter_1_A;
        counter_1_A = 0;
        if (!primask) __enable_irq();

        speed_1 = (float)cnt / MOTOR_BIANMAQI * PI * MOTOR_WHEEL_D * 100; // 轮速 mm/s（有符号）
    }
    if (motor_id == 2) {
        primask = __get_PRIMASK();
        __disable_irq();
        cnt = counter_2_A;
        counter_2_A = 0;
        if (!primask) __enable_irq();

        speed_2 = (float)cnt / MOTOR_BIANMAQI * PI * MOTOR_WHEEL_D * 100; // 轮速 mm/s（有符号）
    }
}
 
/* 速度环增益：误差单位 mm/s，输出单位 PWM 计数(0~4000)
 * 原 0.5/0.4 是开环时凑的，闭环两三拍就打满 4000，必然过冲。
 * 现 0.15/0.02：误差 400 时每 10ms 只加 60+8，约 200ms 爬到目标。
 * 调参顺序：先把 Ki 设 0，调 Kp 到"能跟上但不来回摆"，再把 Ki 从 0.01 加。
 */
float Kp = 0.15f;
float Ki = 0.02f;

float PWM_1_duty = 0.0f;  //电机1的PWM累加器（带符号，0~4000）
float target_speed_1 = 0;
float last_error_1 = 0;   //上次误差
float current_error_1 = 0;//当前误差


float PWM_2_duty = 0.0f;  //电机2的PWM累加器（带符号，0~4000）
float target_speed_2 = 0;
float last_error_2 = 0;   //上次误差
float current_error_2 = 0;//当前误差


//增量pid公式
void motor_PID_control(uint8_t motor_id)
{
    float error;

    if (motor_id == 1)
    {
        error = target_speed_1 - speed_1;
        current_error_1 = error;

        /* 先在 float 里累加，允许负增量 */
        PWM_1_duty += Kp * (current_error_1 - last_error_1) + Ki * current_error_1;
        last_error_1 = current_error_1;

        /* 统一在 limit_duty 里做双向限幅 */
        PWM_1_duty = limit_duty(PWM_1_duty);

        motor_set_duty(motor_id, (uint32_t)PWM_1_duty);
    }
    else if (motor_id == 2)
    {
        error = target_speed_2 - speed_2;
        current_error_2 = error;

        PWM_2_duty += Kp * (current_error_2 - last_error_2) + Ki * current_error_2;
        last_error_2 = current_error_2;

        /* 统一在 limit_duty 里做双向限幅 */
        PWM_2_duty = limit_duty(PWM_2_duty);

        motor_set_duty(motor_id, (uint32_t)PWM_2_duty);
    }
}



void MOTOR_PID_INST_IRQHandler()//PID定时器中断服务函数
{
    switch (DL_Timer_getPendingInterrupt(MOTOR_PID_INST))
    {
    case DL_TIMER_IIDX_LOAD:
        adjust_motor();      //读灰度、算出黑线偏移误差 →修改左右两个电机的 target_speed_1 + target_speed_2
        calculate_speed(1);  //计算电机1的实际速度
        motor_PID_control(1);//用上面两个代入pid公式
        calculate_speed(2);
        motor_PID_control(2);
        break;
    // case DL_TIMER_IIDX_COMPARE_0:
    //     status = (status + 3 -1) % 3;
    //     /* code */
    //     break;
    
    default:
        break;
    }
}


/*灰度传感器 → huidu_get_value() 读8路 → adjust_motor() 判断压线在这里给理想速度赋值
        → 给 target_speed_1/2 赋档位值（如250）
        → motor_PID_control() 拿 target 和实际 speed 比误差
        → 调 PWM → 电机转
*/
