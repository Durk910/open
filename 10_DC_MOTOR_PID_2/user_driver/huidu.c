#include "huidu.h"

uint16_t huidu_value[8] = {0, 0, 0, 0, 0, 0, 0, 0};

uint8_t get_gpio_state( GPIO_Regs *gpio_port, uint32_t gpio) {
    uint32_t high_bits = DL_GPIO_readPins(gpio_port, gpio); //返回是掩码不一定是1，如2的九次方
    if((high_bits & gpio) != 0) return 1;
    else return 0;
}


void huidu_get_value() 
{
    huidu_value[0] = get_gpio_state(huidu_L4_PORT, huidu_L4_PIN);
    huidu_value[1] = get_gpio_state(huidu_L3_PORT, huidu_L3_PIN);
    huidu_value[2] = get_gpio_state(huidu_L2_PORT, huidu_L2_PIN);
    huidu_value[3] = get_gpio_state(huidu_L1_PORT, huidu_L1_PIN);
    huidu_value[4] = get_gpio_state(huidu_R1_PORT, huidu_R1_PIN);
    huidu_value[5] = get_gpio_state(huidu_R2_PORT, huidu_R2_PIN);
    huidu_value[6] = get_gpio_state(huidu_R3_PORT, huidu_R3_PIN);
    huidu_value[7] = get_gpio_state(huidu_R4_PORT, huidu_R4_PIN);
}

float target_speed_5[5]  = { 20 , 50 , 70 , 200 , 300};








//豆包
extern float target_speed_1;
extern float target_speed_2;
   /* 8 路权重：L4 L3 L2 L1 R1 R2 R3 R4 */
static const int8_t huidu_weight[8] = {-4, -3, -2, -1, 1, 2, 3, 4};

void adjust_motor(void)
{
    int i;
    int black_cnt = 0;
    int sum_pos = 0;
    int all_black = 1;
    float error;
    int inner_speed;

    huidu_get_value();

    /* 统计压线数量 + 加权位置，同时判断是否全黑 */
    for (i = 0; i < 8; i++)
    {
        if (huidu_value[i] == 1)
        {
            black_cnt++;
            sum_pos += huidu_weight[i];
        }
        else
        {
            all_black = 0;
        }
    }

    /* 8 路全黑：十字路口/边界，停车 */
    if (all_black)
    {
        motor_set_direction(1, 0);
        motor_set_direction(2, 0);
        target_speed_1 = 0;
        target_speed_2 = 0;
        return;
    }

    /* 全部没检测到线：保持上一次速度和方向，继续找线 */
    if (black_cnt == 0)
    {
        return;
    }

    /* 偏差：负 = 线偏左，正 = 线偏右，范围 -4 ~ +4 */
    error = (float)sum_pos / black_cnt;

    motor_set_direction(1, 1);
    motor_set_direction(2, 1);

    if (error > -1.5f && error < 1.5f)
    {
        /* 居中：左右同速直行 */
        target_speed_1 = target_speed_5[3];
        target_speed_2 = target_speed_5[3];
    }
    else if (error < 0)
    {
        /* 线偏左，左转：左轮(内侧)慢，右轮(外侧)快 */
        /* 越偏内侧越慢：-1~-2 用[2]，-3 用[1]，-4 用[0] */
        if (error <= -3.5f)      inner_speed = target_speed_5[0];
        else if (error <= -2.5f) inner_speed = target_speed_5[1];
        else                     inner_speed = target_speed_5[2];

        target_speed_1 = inner_speed;
        target_speed_2 = target_speed_5[3];
    }
    else
    {
        /* 线偏右，右转：右轮(内侧)慢，左轮(外侧)快 */
        if (error >= 3.5f)       inner_speed = target_speed_5[0];
        else if (error >= 2.5f)  inner_speed = target_speed_5[1];
        else                     inner_speed = target_speed_5[2];

        target_speed_1 = target_speed_5[3];
        target_speed_2 = inner_speed;
    }
}
    


