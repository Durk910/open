#include "huidu.h"

uint8_t huidu_value[8] = {0, 0, 0, 0, 0, 0, 0, 0};

uint8_t get_gpio_state( GPIO_Regs *gpio_port, uint32_t gpio) {
    uint32_t high_bits = DL_GPIO_readPins(gpio_port, gpio); //返回是掩码不一定是1，如2的九次方
    if((high_bits & gpio) != 0) return 1;
    else return 0;
}


void huidu_get_value() 
{
    huidu_value[0] = get_gpio_state(HUIDU_PORT, HUIDU_H1);
    huidu_value[1] = get_gpio_state(HUIDU_PORT, HUIDU_H2);
    huidu_value[2] = get_gpio_state(HUIDU_PORT, HUIDU_H3);
    huidu_value[3] = get_gpio_state(HUIDU_PORT, HUIDU_H4);
    huidu_value[4] = get_gpio_state(HUIDU_PORT, HUIDU_H5);
    huidu_value[5] = get_gpio_state(HUIDU_PORT, HUIDU_H6);
    huidu_value[6] = get_gpio_state(HUIDU_PORT, HUIDU_H7);
    huidu_value[7] = get_gpio_state(HUIDU_PORT, HUIDU_H8);
}