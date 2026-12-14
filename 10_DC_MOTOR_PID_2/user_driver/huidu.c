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

        /* 实测：黑线/无反射时 OUT 为高电平，白底为低电平 */
        if (DL_GPIO_readPins(huidu_GRAY_OUT_PORT, huidu_GRAY_OUT_PIN) & huidu_GRAY_OUT_PIN)
            huidu_value[ch] = 1;   /* 黑色（黑线） */
        else
            huidu_value[ch] = 0;   /* 白色 */
    }
}

float target_speed_5[5]  = { 125 , 175 , 200 , 400 , 500};




//al改写
extern float target_speed_1;
extern float target_speed_2;
   /* 8 路权重：L4 L3 L2 L1 R1 R2 R3 R4 */
//static const int8_t huidu_weight[8] = {-4, -3, -2, -1, 1, 2, 3, 4};

/* ================= 循迹状态机 + PD ================= */
typedef enum
{
    ST_LINE = 0,    /* 正常循迹 */
    ST_LOST,        /* 丢线 */
    ST_TURN_L,      /* 左直角转弯 */
    ST_TURN_R,      /* 右直角转弯 */
    ST_CROSS,       /* 十字/起跑线 */
    ST_FINISH       /* 跑够圈数，停车 */
} track_state_t;

static const int8_t huidu_weight[8] = {-4, -3, -2, -1, 1, 2, 3, 4};

static track_state_t track_state = ST_LINE;
static uint16_t state_cnt = 0;

static int8_t  last_side = 0;    /* -1: 线最后在左, +1: 线最后在右 */
static float   last_err  = 0.0f;

static uint16_t cross_count  = 0;  /* 十字/起跑线计数 */
static uint8_t  cross_locked = 0;  /* 防止一次全黑重复计数 */
static uint8_t  armed        = 0;  /* 先看见过正常线之后才开始计圈，避免起跑线被算第 1 圈 */

/* 调试遥测用：main.c 通过这两个变量看状态机和圈数 */
volatile uint8_t  g_track_state = 0;
volatile uint16_t g_cross_count = 0;

/* 循迹 PD 参数 */
#define LINE_BASE_SPEED  360.0f
#define LINE_MIN_SPEED   140.0f
#define LINE_KP          45.0f
#define LINE_KD          15.0f

/* 状态机参数（一个周期 = 10ms） */
#define TURN_CONFIRM     3       /* 连续 3 个周期确认直角 = 30ms,边跑边确认，明显冲出去改为2或者降低直线速度 */
#define TURN_SPEED       300.0f  /* 转弯时外侧轮目标速度 */
#define TURN_TIMEOUT     150     /* 1.5s 还没回线 -> LOST */
#define LOST_TIMEOUT     50      /* 0.5s 还找不到线 -> 停车 */
#define CROSS_CONFIRM    3       /* 连续 3 个周期全黑确认 */
#define CROSS_TIME       30      /* 300ms 直行通过十字 */
#define CROSS_SPEED      (LINE_BASE_SPEED * 0.6f)
#define TARGET_LAPS      3       /* 跑够 3 圈停车（起跑线不计，见 armed） */

/* 加权误差 + PD：输出左右轮目标速度 */
static void line_follow_pd(uint8_t n, int16_t wsum)
{
    float err, d, corr, base, ae, l, r;

    if (n == 0) return;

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

    /* err 为负（线在左）时 corr 为负：左轮变慢、右轮变快 -> 向左转 */
    l = base + corr;
    r = base - corr;
    if (l < 0.0f) l = 0.0f;
    if (r < 0.0f) r = 0.0f;

    target_speed_1 = l;
    target_speed_2 = r;
}

/* 丢线时按最后方向找线 */
static void lost_search(void)
{
    if (last_side < 0)
    {
        target_speed_1 = LINE_MIN_SPEED;
        target_speed_2 = LINE_BASE_SPEED;
    }
    else if (last_side > 0)
    {
        target_speed_1 = LINE_BASE_SPEED;
        target_speed_2 = LINE_MIN_SPEED;
    }
    else
    {
        target_speed_1 = LINE_MIN_SPEED;
        target_speed_2 = LINE_MIN_SPEED;
    }
}

void adjust_motor(void)
{
    uint8_t i;
    uint8_t n = 0;          /* 压线的探头数量 */
    int16_t wsum = 0;       /* 权重和 */
    uint8_t left_edge, right_edge, center;

    huidu_get_value();

    for (i = 0; i < 8; i++)
    {
        if (huidu_value[i])
        {
            wsum += huidu_weight[i];
            n++;
        }
    }

    left_edge  = (huidu_value[0] | huidu_value[1]) ? 1 : 0;  /* L4/L3 */
    right_edge = (huidu_value[6] | huidu_value[7]) ? 1 : 0;  /* R3/R4 */
    center     = (huidu_value[3] | huidu_value[4]) ? 1 : 0;  /* L1/R1 */

    motor_set_direction(1, 1);
    motor_set_direction(2, 1);

    switch (track_state)
    {
    case ST_LINE:
        if (n == 8)
        {
            if (++state_cnt >= CROSS_CONFIRM)
            {
                /* 连续 3 帧全黑才计数，避免单帧噪声多算一圈 */
                if (armed && !cross_locked)
                {
                    cross_locked = 1;
                    cross_count++;

                    if (cross_count >= TARGET_LAPS)
                    {
                        /* 跑够圈数：刹停，状态保持到重新上电 */
                        track_state = ST_FINISH;
                        target_speed_1 = 0.0f;
                        target_speed_2 = 0.0f;
                        motor_set_direction(1, 0);
                        motor_set_direction(2, 0);
                        break;
                    }
                }
                state_cnt = 0;
                last_err = 0.0f;
                track_state = ST_CROSS;
                target_speed_1 = CROSS_SPEED;
                target_speed_2 = CROSS_SPEED;
            }
            else
            {
                line_follow_pd(n, wsum);
            }
        }
        else if (n == 0)
        {
            track_state = ST_LOST;
            state_cnt = 0;
            last_err = 0.0f;
            lost_search();
        }
        else if (left_edge && !center && !right_edge)
        {
            if (++state_cnt >= TURN_CONFIRM)
            {
                track_state = ST_TURN_L;
                state_cnt = 0;
                last_err = 0.0f;
                target_speed_1 = 0.0f;
                target_speed_2 = TURN_SPEED;
            }
            else
            {
                line_follow_pd(n, wsum);
            }
        }
        else if (right_edge && !center && !left_edge)
        {
            if (++state_cnt >= TURN_CONFIRM)
            {
                track_state = ST_TURN_R;
                state_cnt = 0;
                last_err = 0.0f;
                target_speed_1 = TURN_SPEED;
                target_speed_2 = 0.0f;
            }
            else
            {
                line_follow_pd(n, wsum);
            }
        }
        else
        {
            state_cnt = 0;
            cross_locked = 0;
            armed = 1;
            line_follow_pd(n, wsum);
        }
        break;

    case ST_LOST:
        if (n > 0)
        {
            track_state = ST_LINE;
            state_cnt = 0;
            last_err = 0.0f;
            line_follow_pd(n, wsum);
        }
        else if (++state_cnt > LOST_TIMEOUT)
        {
            target_speed_1 = 0.0f;
            target_speed_2 = 0.0f;
            motor_set_direction(1, 0);
            motor_set_direction(2, 0);
        }
        else
        {
            lost_search();
        }
        break;

    case ST_TURN_L:
        if (center && n > 0)
        {
            track_state = ST_LINE;
            state_cnt = 0;
            last_err = 0.0f;
            line_follow_pd(n, wsum);
        }
        else if (++state_cnt > TURN_TIMEOUT)
        {
            track_state = ST_LOST;
            state_cnt = 0;
            last_err = 0.0f;
            lost_search();
        }
        else
        {
            target_speed_1 = 0.0f;
            target_speed_2 = TURN_SPEED;
        }
        break;

    case ST_TURN_R:
        if (center && n > 0)
        {
            track_state = ST_LINE;
            state_cnt = 0;
            last_err = 0.0f;
            line_follow_pd(n, wsum);
        }
        else if (++state_cnt > TURN_TIMEOUT)
        {
            track_state = ST_LOST;
            state_cnt = 0;
            last_err = 0.0f;
            lost_search();
        }
        else
        {
            target_speed_1 = TURN_SPEED;
            target_speed_2 = 0.0f;
        }
        break;

    case ST_CROSS:
        target_speed_1 = CROSS_SPEED;
        target_speed_2 = CROSS_SPEED;
        if (n < 8)
        {
            track_state = ST_LINE;
            state_cnt = 0;
            cross_locked = 0;
            last_err = 0.0f;
            line_follow_pd(n, wsum);
        }
        else if (++state_cnt >= CROSS_TIME)
        {
            track_state = ST_LINE;
            state_cnt = 0;
            /* 如果还全黑，cross_locked 保持 1，避免重复计数 */
        }
        break;

    case ST_FINISH:
        target_speed_1 = 0.0f;
        target_speed_2 = 0.0f;
        motor_set_direction(1, 0);
        motor_set_direction(2, 0);
        break;

    default:
        track_state = ST_LINE;
        state_cnt = 0;
        break;
    }

    /* 给遥测用 */
    g_track_state = (uint8_t)track_state;
    g_cross_count = cross_count;
}

/*                     n == 0
        ┌──────────────────────────────────────────► ST_LOST (1)
        │                                              │
        │  n > 0                                       │ 超时 0.5s
        │◄─────────────────────────────────────────────┘
        │                                               ▼
   ┌───────────────┐                                  停车
   │   ST_LINE     │
   │     (0)       │
   │   正常循迹 PD  │
   └───────────────┘
        │
        │ 8 路全黑连续 3 拍
        ├──────────────────────► ST_CROSS (4) ── n<8 或 300ms ──► ST_LINE
        │
        │ 左外沿压线、中间没压，连续 3 拍
        ├──────────────────────► ST_TURN_L (2) ── center 压线 ──► ST_LINE
        │                               │
        │                               └── 超时 1.5s ──► ST_LOST
        │
        │ 右外沿压线、中间没压，连续 3 拍
        └──────────────────────► ST_TURN_R (3) ── center 压线 ──► ST_LINE
                                        │
                                        └── 超时 1.5s ──► ST_LOST

状态编号（遥测里的 ST）

┌─────┬───────────┬─────────────┐
│ ST  │   状态    │    含义     │
├─────┼───────────┼─────────────┤
│ 0   │ ST_LINE   │ 正常循迹    │
├─────┼───────────┼─────────────┤
│ 1   │ ST_LOST   │ 丢线        │
├─────┼───────────┼─────────────┤
│ 2   │ ST_TURN_L │ 左直角转弯  │
├─────┼───────────┼─────────────┤
│ 3   │ ST_TURN_R │ 右直角转弯  │
├─────┼───────────┼─────────────┤
│ 4   │ ST_CROSS  │ 十字/起跑线 │
└─────┴───────────┴─────────────┘
*/

