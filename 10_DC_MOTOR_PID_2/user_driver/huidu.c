#include "huidu.h"
#include "motor.h"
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

float target_speed_5[5]  = { 125 , 175 , 200 , 400 , 500};


//豆包
extern float target_speed_1;
extern float target_speed_2;
   /* 8 路权重：L4 L3 L2 L1 R1 R2 R3 R4 */
//static const int8_t huidu_weight[8] = {-4, -3, -2, -1, 1, 2, 3, 4};

void adjust_motor(void)
{
    huidu_get_value();

    /* 1. 完全没有线：正转，按当前较慢一侧速度直行找线 */
    if (huidu_value[0] == 0 && huidu_value[1] == 0 && huidu_value[2] == 0 && huidu_value[3] == 0
     && huidu_value[4] == 0 && huidu_value[5] == 0 && huidu_value[6] == 0 && huidu_value[7] == 0)
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        float min_speed = target_speed_1 < target_speed_2 ? target_speed_1 : target_speed_2;
        if (min_speed < target_speed_5[0]) min_speed = target_speed_5[0]; /* 防止初始速度为0导致不动 */
        target_speed_1 = min_speed;
        target_speed_2 = min_speed;
    }

    /* 2. 8路全黑：十字路口/终点，停车 */
    else if (huidu_value[0] == 1 && huidu_value[1] == 1 && huidu_value[2] == 1 && huidu_value[3] == 1
          && huidu_value[4] == 1 && huidu_value[5] == 1 && huidu_value[6] == 1 && huidu_value[7] == 1)
    {
        motor_set_direction(1, 0);
        motor_set_direction(2, 0);
        target_speed_1 = 0;
        target_speed_2 = 0;
    }

    /* 3. 居中：外侧6路(L4 L3 L2 R2 R3 R4)全没压，只有中间 L1/R1 压 → 直行 */
    else if (huidu_value[0] == 0 && huidu_value[1] == 0 && huidu_value[2] == 0
          && huidu_value[5] == 0 && huidu_value[6] == 0 && huidu_value[7] == 0
          && (huidu_value[3] == 1 || huidu_value[4] == 1))
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        target_speed_1 = target_speed_5[3];
        target_speed_2 = target_speed_5[3];
    }

    /* 4. 线偏左：左轮(内侧)慢、右轮(外侧)快，越靠外弯越急 */
    else if (huidu_value[0] == 1)                          /* L4 最左：急左转 */
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        target_speed_1 = target_speed_5[0];
        target_speed_2 = target_speed_5[3];
    }
    else if (huidu_value[0] == 0 && huidu_value[1] == 1)    /* L3 */
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        target_speed_1 = target_speed_5[1];
        target_speed_2 = target_speed_5[3];
    }
    else if (huidu_value[0] == 0 && huidu_value[1] == 0 && huidu_value[2] == 1) /* L2 */
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        target_speed_1 = target_speed_5[2];
        target_speed_2 = target_speed_5[3];
    }

    /* 5. 线偏右：右轮(内侧)慢、左轮(外侧)快 */
    else if (huidu_value[7] == 1)                          /* R4 最右：急右转 */
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        target_speed_1 = target_speed_5[3];
        target_speed_2 = target_speed_5[0];
    }
    else if (huidu_value[7] == 0 && huidu_value[6] == 1)    /* R3 */
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        target_speed_1 = target_speed_5[3];
        target_speed_2 = target_speed_5[1];
    }
    else if (huidu_value[7] == 0 && huidu_value[6] == 0 && huidu_value[5] == 1) /* R2 */
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        target_speed_1 = target_speed_5[3];
        target_speed_2 = target_speed_5[2];
    }

    /* 6. 兜底：没匹配上就直行 */
    else
    {
        motor_set_direction(1, 1);
        motor_set_direction(2, 1);
        target_speed_1 = target_speed_5[3];
        target_speed_2 = target_speed_5[3];
    }
}

    


