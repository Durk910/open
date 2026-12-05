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

/* ================= 新的循迹控制：加权误差 + PD ================= */
static const int8_t huidu_weight[8] = {-4, -3, -2, -1, 1, 2, 3, 4};

static int8_t last_side = 0;    /* -1: 线最后在左, +1: 线最后在右 */
static float  last_err  = 0.0f;

#define LINE_BASE_SPEED  360.0f
#define LINE_MIN_SPEED   140.0f
#define LINE_KP          45.0f
#define LINE_KD          15.0f

void adjust_motor(void)
{
    uint8_t i;
    uint8_t n = 0;          /* 压线的探头数量 */
    int16_t wsum = 0;       /* 权重和 */
    float err, d, corr, base, ae, l, r;

    huidu_get_value();

    for (i = 0; i < 8; i++)
    {
        if (huidu_value[i])
        {
            wsum += huidu_weight[i];
            n++;
        }
    }

    motor_set_direction(1, 1);
    motor_set_direction(2, 1);

    /* 全白：丢线，按最后看到线的方向转向找线 */
    if (n == 0)
    {
        if (last_side < 0)          /* 线最后在左 -> 左转 */
        {
            target_speed_1 = LINE_MIN_SPEED;
            target_speed_2 = LINE_BASE_SPEED;
        }
        else if (last_side > 0)     /* 线最后在右 -> 右转 */
        {
            target_speed_1 = LINE_BASE_SPEED;
            target_speed_2 = LINE_MIN_SPEED;
        }
        else                        /* 没记忆 -> 慢速直行找线 */
        {
            target_speed_1 = LINE_MIN_SPEED;
            target_speed_2 = LINE_MIN_SPEED;
        }
        last_err = 0.0f;
        return;
    }

    /* 全黑：先当十字/起跑线，直行通过；终点停车需要任务层另外判断 */
    if (n == 8)
    {
        target_speed_1 = LINE_BASE_SPEED * 0.6f;
        target_speed_2 = LINE_BASE_SPEED * 0.6f;
        last_err = 0.0f;
        return;
    }

    err = (float)wsum / (float)n;   /* -4 .. +4，负=线在左，正=线在右 */
    if (err < 0.0f)      last_side = -1;
    else if (err > 0.0f) last_side =  1;

    d = err - last_err;
    last_err = err;

    corr = LINE_KP * err + LINE_KD * d;

    /* 偏差越大，基础速度越低（弯道自动减速） */
    ae = (err < 0.0f) ? -err : err;
    base = LINE_BASE_SPEED - 40.0f * ae;
    if (base < LINE_MIN_SPEED) base = LINE_MIN_SPEED;

    /* err 为负（线在左）时 corr 为负：左轮 base+corr 变慢、右轮变快 -> 向左转 */
    l = base + corr;
    r = base - corr;
    if (l < 0.0f) l = 0.0f;
    if (r < 0.0f) r = 0.0f;

    target_speed_1 = l;
    target_speed_2 = r;
}

    


