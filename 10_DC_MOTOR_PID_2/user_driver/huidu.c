#include "huidu.h"
#include "motor.h"
volatile uint16_t huidu_value[8] = {0, 0, 0, 0, 0, 0, 0, 0};

uint8_t get_gpio_state( GPIO_Regs *gpio_port, uint32_t gpio) 
{
    uint32_t high_bits = DL_GPIO_readPins(gpio_port, gpio); //返回是掩码不一定是1，如2的九次方
    if((high_bits & gpio) != 0) return 1;
    else return 0;
}


/* ===== 8 路灰度：3 根地址线选通 + OUT 读取 =====
 * A0 = PB8, A1 = PB9, A2 = PB14，必须在同一个 GPIO 端口
 */
#define GRAY_ADDR_PORT   huidu_A0_PORT
#define GRAY_ADDR_MASK   (huidu_A0_PIN | huidu_A1_PIN | huidu_A2_PIN)

static void gray_select(uint8_t ch)//读各路灰度传感器的值，判断黑线现在在哪个位置，返回一个结果（偏移 / 位置标记），给后面 PID 用

{
    uint32_t mask = 0;

    if (ch & 0x01) mask |= huidu_A0_PIN;//掩码是从0开始数，然后当成二进制计算
    if (ch & 0x02) mask |= huidu_A1_PIN;
    if (ch & 0x04) mask |= huidu_A2_PIN;

    /* 只改这三根地址线，不动同端口的其他引脚 */
    DL_GPIO_writePinsVal(GRAY_ADDR_PORT, GRAY_ADDR_MASK, mask);//(端口, 掩码, 值)合成后是分开检查每一位然后拉高
    delay_cycles(80);          /* 等选通稳定，约 1us */
}

void huidu_get_value(void)
   {
     uint8_t ch;
    for (ch = 0; ch < 8; ch++)
    {
        gray_select(ch);//得到每一位的值，是101还是什么的

        if (DL_GPIO_readPins(huidu_GRAY_OUT_PORT, huidu_GRAY_OUT_PIN) & huidu_GRAY_OUT_PIN)
            huidu_value[ch] = 1;   /* 黑色 */
        else
            huidu_value[ch] = 0;   /* 白色 */
    }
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

    


