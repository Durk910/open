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

void adjust_motor()
{
    huidu_get_value();
    if (huidu_value[])
    {
        /* code */
    }
    


}