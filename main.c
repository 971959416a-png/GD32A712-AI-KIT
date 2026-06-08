#include "gd32a7xx.h"
#include "gd32a712_evb.h"
#include "systick.h"

#include "LED.h"
#include "SR04.h"
#include "Yolo_Distance.h"
#include "vehicle_ctrl.h"

#include <stdint.h>
#include <stdio.h>

/* ============================================================
 * 1. 用户配置区
 * ============================================================ */

/*
 * 是否使用固定测试 YOLO 数据
 *
 * 1：使用下面 TEST_X1、TEST_X2、TEST_Y1、TEST_Y2 测试
 * 0：预留给后续 CAN 接收 YOLO 数据
 */
#define USE_TEST_YOLO_DATA        1

/*
 * YOLO 距离和 SR04 距离相差超过这个值时，
 * 优先使用 SR04 测距结果。
 *
 * 单位：mm
 */
#define DISTANCE_DIFF_LIMIT_MM    1500.0f

/*
 * 没有目标时，矩阵大灯默认背景亮度
 */
#define ADB_BACKGROUND_VALUE      25

/*
 * 主循环刷新周期
 */
#define MAIN_LOOP_DELAY_MS        200

/*
 * 固定测试 YOLO 框
 * 后面 CAN 通信接好后，这里可以不用
 */
#define TEST_X1                   250
#define TEST_X2                   390
#define TEST_Y1                   -187
#define TEST_Y2                   827


/* ============================================================
 * 2. PC0 检测位相关变量
 * ============================================================ */

/*
 * PC0 用作 WS2812B 最后一颗 DO 回读检测。
 *
 * g_do_edge_detected:
 *   本轮是否检测到 PC0 跳变。
 *
 * g_do_edge_count:
 *   从上电到现在累计检测到多少次跳变。
 */
volatile uint8_t  g_do_edge_detected = 0;
volatile uint32_t g_do_edge_count = 0;

/*
 * 如果你的 LED.c 里已经实现了最后 DO 检测，
 * 一般会有这两个变量。
 *
 * g_ws2812_do_detected:
 *   LED.c 里的 ws2812_send_and_check_last_do() 会用它判断发送期间是否检测到 DO 波形。
 *
 * g_ws2812_chain_ok:
 *   1：WS2812B 数据链正常
 *   0：最后 DO 没有检测到波形，可能中间断路
 */
extern volatile uint8_t g_ws2812_do_detected;
extern volatile uint8_t g_ws2812_chain_ok;


/* ============================================================
 * 3. CAN / YOLO 结果预留接口
 * ============================================================ */

/*
 * YOLO 检测结果结构体
 *
 * valid:
 *   1：当前有有效目标
 *   0：当前没有目标
 *
 * x1, x2, y1, y2:
 *   YOLO 检测框坐标
 */
typedef struct {
    uint8_t valid;
    int x1;
    int x2;
    int y1;
    int y2;
} YoloResult;


/*
 * 后续 CAN 接收完成后，可以把 CAN 解码结果放进这些变量。
 *
 * 例如 CAN 收到 0x201 帧后：
 *   g_can_yolo_x1 = ...
 *   g_can_yolo_x2 = ...
 *   g_can_yolo_y1 = ...
 *   g_can_yolo_y2 = ...
 *   g_can_yolo_ready = 1;
 */
volatile uint8_t g_can_yolo_ready = 0;
volatile int g_can_yolo_x1 = 0;
volatile int g_can_yolo_x2 = 0;
volatile int g_can_yolo_y1 = 0;
volatile int g_can_yolo_y2 = 0;


/* ============================================================
 * 4. 函数声明
 * ============================================================ */

void cache_enable(void);

static void linflexd_uart_config(void);
static void do_check_input_init(void);

static uint8_t yolo_result_get(YoloResult *result);
static void process_yolo_result(const YoloResult *result);
static void adb_show_normal_light(void);

static void uart_send_char(uint8_t ch);
static void uart_send_string(const char *str);
static void uart_send_uint(uint32_t num);
static void uart_send_float_1(float value);

static void uart_report_status(float yolo_distance_mm,
                               float sr04_distance_mm,
                               float final_distance_mm,
                               uint8_t used_sr04);

static float abs_float(float value);


/* ============================================================
 * 5. LINFlexD UART 初始化参数
 * ============================================================ */

linflexd_uart_parameter_struct linflexd_uart_initpara = {
    .baudrate = 115200,
    .parityenable = DISABLE,
    .stopbitscount = LINFLEXD_UART_ONE_STOP_BIT,
    .wordlength = LINFLEXD_UART_8_BITS,
    .txmodetype = LINFLEXD_UART_TXRX_BUFFER_MODE,
    .rxmodetype = LINFLEXD_UART_TXRX_BUFFER_MODE
};


/* ============================================================
 * 6. 主函数
 * ============================================================ */

int main(void)
{
    //YoloResult yolo;

    /*
     * 系统基础初始化
     */
    cache_enable();
    systick_config();

    /*
     * 串口初始化
     * 使用 PH7 / PH8，也就是 LINFlexD UART1
     */
    linflexd_uart_config();

    /*
     * PC0 初始化
     * 用作 WS2812B 最后一颗 DO 检测输入
     */
    do_check_input_init();

    /*
     * SR04 初始化
     * PA7 = Trig
     * PA6 = Echo
     */
    hcsr04_init();
		vehicle_hardware_init();
    /*
     * WS2812B 矩阵初始化，默认全灭
     */
    ws2812_init_and_fill(0, 0, 0);
    delay_1ms(500);

    uart_send_string("\r\n====================================\r\n");
    uart_send_string("GD32A7 ADB MAIN START\r\n");
    uart_send_string("UART : LINFlexD UART1, PH7 TX / PH8 RX\r\n");
    uart_send_string("DO   : PC0, WS2812B last DO check input\r\n");
    uart_send_string("SR04 : PA7 Trig, PA6 Echo\r\n");
    uart_send_string("CAN  : reserved, not enabled now\r\n");
    uart_send_string("====================================\r\n");

    while (1)
    {
        /*
         * 1. 获取 YOLO 结果
         *
         * 当前版本：
         *   使用固定测试框。
         *
         * 后续 CAN 版本：
         *   yolo_result_get() 从 CAN 接收变量里取数据。
         */
        //if (yolo_result_get(&yolo)) {
            /*
             * 有目标：处理 YOLO + SR04 + ADB 遮挡
             */
            //process_yolo_result(&yolo);
       // } else {
            /*
             * 没有目标：恢复默认暗白光
             */
            //adb_show_normal_light();
        //}

        /*
         * 2. 如果 WS2812B 数据链检测异常，串口报警
         */
       // if (g_ws2812_chain_ok == 0) {
           // uart_send_string("\r\nERROR: WS2812 DATA CHAIN ERROR\r\n");
       // }
				
				struct vechile my_vechile = get_vechile_ctrl_val();
				printf("--- Vehicle Control System ---\r\n");
        
        if (my_vechile.system_fault) {
            printf("[!] STATUS: SENSOR FAULT! Power Cut-off!\r\n");
            printf("    Raw ADC -> Steer: %04d | Throttle: %04d\r\n", my_vechile.steer_raw, my_vechile.throttle_raw);
        } else {
            printf("[*] STATUS: NORMAL\r\n");
            // 使用 %3d 保证对齐，输出百分比需要用 %% 
            printf("    Throttle : %3d %%\r\n", my_vechile.throttle_percent);
            
            if (my_vechile.steer_angle == 0) {
                printf("    Steering : Center (0 deg)\r\n");
            } else if (my_vechile.steer_angle > 0) {
                printf("    Steering : Right +%d deg\r\n", my_vechile.steer_angle);
            } else {
                printf("    Steering : Left  %d deg\r\n", my_vechile.steer_angle); // steer_angle本身带负号
            }
        }
        printf("------------------------------\r\n");

        delay_1ms(MAIN_LOOP_DELAY_MS);
    }
}


/* ============================================================
 * 7. YOLO 结果获取接口
 * ============================================================ */

static uint8_t yolo_result_get(YoloResult *result)
{
    if (result == 0) {
        return 0;
    }

#if USE_TEST_YOLO_DATA

    /*
     * 当前先使用固定测试框
     *
     * 这个测试框会让矩阵中间附近区域熄灭。
     */
    result->valid = 1;
    result->x1 = TEST_X1;
    result->x2 = TEST_X2;
    result->y1 = TEST_Y1;
    result->y2 = TEST_Y2;

    return result->valid;

#else

    /*
     * 后续 CAN 接收版本预留
     *
     * 当 CAN 接收到 YOLO 数据后，
     * 在 CAN 接收中断或解析函数里设置：
     *
     *   g_can_yolo_x1 = ...
     *   g_can_yolo_x2 = ...
     *   g_can_yolo_y1 = ...
     *   g_can_yolo_y2 = ...
     *   g_can_yolo_ready = 1;
     */
    if (g_can_yolo_ready == 0) {
        result->valid = 0;
        return 0;
    }

    g_can_yolo_ready = 0;

    result->valid = 1;
    result->x1 = g_can_yolo_x1;
    result->x2 = g_can_yolo_x2;
    result->y1 = g_can_yolo_y1;
    result->y2 = g_can_yolo_y2;

    return 1;

#endif
}


/* ============================================================
 * 8. YOLO + SR04 + ADB 处理逻辑
 * ============================================================ */

static void process_yolo_result(const YoloResult *result)
{
    ObjectBoundary boundary;

    float yolo_distance_mm;
    float sr04_distance_mm;
    float final_distance_mm;
    float diff_mm;

    uint8_t used_sr04 = 0;

    if (result == 0 || result->valid == 0) {
        return;
    }

    /*
     * 1. 根据 YOLO 检测框计算角度和距离
     *
     * 这里会得到：
     *   boundary.left_angle
     *   boundary.right_angle
     *   boundary.top_angle
     *   boundary.bottom_angle
     *   boundary.distance
     */
    boundary = calculate_boundary_angles(result->x1,
                                         result->x2,
                                         result->y1,
                                         result->y2);

    yolo_distance_mm = boundary.distance;
    final_distance_mm = yolo_distance_mm;

    /*
     * 2. 读取 SR04 辅助测距
     *
     * hcsr04_get_distance_mm() 返回：
     *   >0：测距成功，单位 mm
     *   <0：测距失败，错误码
     */
    sr04_distance_mm = hcsr04_get_distance_mm();

    /*
     * 3. 判断 YOLO 距离和 SR04 距离是否相差过大
     *
     * 注意：
     *   SR04 只能测正前方距离，不能提供目标左右角度。
     *   所以这里只替换 boundary.distance，
     *   不替换目标角度。
     */
    if (sr04_distance_mm > 0.0f) {
        diff_mm = abs_float(yolo_distance_mm - sr04_distance_mm);

        if (diff_mm > DISTANCE_DIFF_LIMIT_MM) {
            /*
             * 差距过大，优先采用 SR04 距离
             */
            boundary.distance = sr04_distance_mm;
            final_distance_mm = sr04_distance_mm;
            used_sr04 = 1;
        }
    }

    /*
     * 4. 根据最终 boundary 更新矩阵大灯
     *
     * update_adb_by_physics() 内部应该完成：
     *   - 全部暗白光
     *   - 目标区域熄灭
     *   - 刷新 WS2812B
     *
     * 如果你已经把 DO 检测整合进 LED.c，
     * update_adb_by_physics() 最后应该调用：
     *   g_ws2812_chain_ok = ws2812_send_and_check_last_do(255);
     */
    update_adb_by_physics(boundary);

    /*
     * 5. 输出调试状态
     */
    uart_report_status(yolo_distance_mm,
                       sr04_distance_mm,
                       final_distance_mm,
                       used_sr04);
}


/* ============================================================
 * 9. 没有目标时恢复正常暗白光
 * ============================================================ */

static void adb_show_normal_light(void)
{
    /*
     * 没有目标时，整块矩阵恢复暗白光
     */
    ws2812_fill(ADB_BACKGROUND_VALUE,
                ADB_BACKGROUND_VALUE,
                ADB_BACKGROUND_VALUE);

#if WS2812_USE_DO_CHECK

    /*
     * 刷新灯板，同时检测最后 DO
     */
    g_ws2812_chain_ok = ws2812_send_and_check_last_do(255);

#else

    /*
     * 普通刷新
     */
    ws2812_refresh(255);
    g_ws2812_chain_ok = 1;

#endif
}


/* ============================================================
 * 10. PC0 检测位初始化
 * ============================================================ */

static void do_check_input_init(void)
{
    /*
     * PC0 用作 WS2812B 最后一颗 DO 检测输入
     *
     * 注意：
     *   不建议用 PB0。
     *   PB0 是 I2C1_SDA，板载有上拉电阻，悬空会偏高。
     */
    rcu_periph_clock_enable(RCU_GPIOC);
    rcu_periph_clock_enable(RCU_SYSCFG);

    /*
     * PC0 输入，下拉
     */
    gpio_mode_set(GPIOC,
                  GPIO_MODE_INPUT,
                  GPIO_PUPD_PULLDOWN,
                  GPIO_PIN_0);

    /*
     * PC0 连接到 EXTI0
     */
    syscfg_exti_line_config(EXTI_SOURCE_GPIOC,
                            EXTI_SOURCE_PIN0);

    /*
     * 双边沿触发：
     *   0 -> 1 触发
     *   1 -> 0 触发
     */
    exti_init(EXTI_0,
              EXTI_INTERRUPT,
              EXTI_TRIG_BOTH);

    exti_interrupt_flag_clear(EXTI_0);

    /*
     * 使能 EXTI0 中断
     */
    nvic_irq_enable(EXTI0_IRQn, 2U, 0U);
}


/* ============================================================
 * 11. EXTI0 中断函数
 * ============================================================ */

/*
 * 注意：
 * 整个工程里只能有一个 EXTI0_IRQHandler。
 *
 * 如果你的 LED.c 里面已经有 EXTI0_IRQHandler，
 * 就要删除 LED.c 里面那个，保留这里这个；
 * 或者删除这里这个，统一放到 LED.c。
 *
 * 这里选择放在 main.c，便于你直接测试。
 */
void EXTI0_IRQHandler(void)
{
    if (RESET != exti_interrupt_flag_get(EXTI_0)) {

        /*
         * 主函数调试用
         */
        g_do_edge_detected = 1;
        g_do_edge_count++;

        /*
         * LED.c 中 ws2812_send_and_check_last_do() 检测用
         *
         * 只要 PC0 有跳变，就说明最后 DO 有波形。
         */
        g_ws2812_do_detected = 1;

        exti_interrupt_flag_clear(EXTI_0);
    }
}


/* ============================================================
 * 12. 串口状态输出
 * ============================================================ */

static void uart_report_status(float yolo_distance_mm,
                               float sr04_distance_mm,
                               float final_distance_mm,
                               uint8_t used_sr04)
{
    uint8_t do_level;

    do_level = gpio_input_bit_get(GPIOC, GPIO_PIN_0);

    uart_send_string("\r\n-------- ADB DEBUG INFO --------\r\n");

    uart_send_string("YOLO distance mm : ");
    uart_send_float_1(yolo_distance_mm);
    uart_send_string("\r\n");

    uart_send_string("SR04 distance mm : ");
    uart_send_float_1(sr04_distance_mm);
    uart_send_string("\r\n");

    uart_send_string("Final distance mm: ");
    uart_send_float_1(final_distance_mm);
    uart_send_string("\r\n");

    uart_send_string("Use SR04 distance: ");
    uart_send_uint(used_sr04);
    uart_send_string("\r\n");

    uart_send_string("DO check pin     : PC0\r\n");

    uart_send_string("DO level         : ");
    uart_send_uint(do_level);
    uart_send_string("\r\n");

    uart_send_string("DO edge flag     : ");
    uart_send_uint(g_do_edge_detected);
    uart_send_string("\r\n");

    uart_send_string("DO edge count    : ");
    uart_send_uint(g_do_edge_count);
    uart_send_string("\r\n");

    uart_send_string("WS2812 chain ok  : ");
    uart_send_uint(g_ws2812_chain_ok);
    uart_send_string("\r\n");

    if (g_ws2812_chain_ok == 0) {
        uart_send_string("ERROR: WS2812 DATA CHAIN ERROR\r\n");
    }

    if (used_sr04) {
        uart_send_string("WARNING: YOLO distance differs greatly from SR04, SR04 used\r\n");
    }

    uart_send_string("--------------------------------\r\n");

    /*
     * 清除本轮边沿标志。
     * 注意：
     *   g_do_edge_count 不清零，用于累计观察。
     */
    g_do_edge_detected = 0;
}


/* ============================================================
 * 13. LINFlexD UART 配置
 * ============================================================ */

static void linflexd_uart_config(void)
{
    /*
     * 使用开发板宏定义：
     *   EVAL_COMA = LINFLEXD_UART1
     *   TX = PH7
     *   RX = PH8
     */
    rcu_linflexd_clock_config(RCU_LINFLEXDSRC_CKSYS, 4);

    rcu_periph_clock_enable(EVAL_COMA_GPIO_CLK);
    rcu_periph_clock_enable(EVAL_COMA_CLK);

    gpio_af_set(EVAL_COMA_GPIO_PORT,
                EVAL_COMA_TX_AF,
                EVAL_COMA_TX_PIN);

    gpio_af_set(EVAL_COMA_GPIO_PORT,
                EVAL_COMA_RX_AF,
                EVAL_COMA_RX_PIN);

    gpio_mode_set(EVAL_COMA_GPIO_PORT,
                  GPIO_MODE_AF,
                  GPIO_PUPD_PULLUP,
                  EVAL_COMA_TX_PIN);

    gpio_output_options_set(EVAL_COMA_GPIO_PORT,
                            GPIO_OTYPE_PP,
                            GPIO_OSPEED_LEVEL_2,
                            EVAL_COMA_TX_PIN);

    gpio_mode_set(EVAL_COMA_GPIO_PORT,
                  GPIO_MODE_AF,
                  GPIO_PUPD_PULLUP,
                  EVAL_COMA_RX_PIN);

    gpio_output_options_set(EVAL_COMA_GPIO_PORT,
                            GPIO_OTYPE_PP,
                            GPIO_OSPEED_LEVEL_2,
                            EVAL_COMA_RX_PIN);

    linflexd_uart_parameter_struct *initpara = &linflexd_uart_initpara;

    linflexd_uart_init(EVAL_COMA, initpara);

    linflexd_uart_receiver_config(EVAL_COMA,
                                  LINFLEXD_UART_RECEIVE_ENABLE);

    linflexd_uart_transmitter_config(EVAL_COMA,
                                     LINFLEXD_UART_TRANSMIT_ENABLE);
}


/* ============================================================
 * 14. 串口发送函数
 * ============================================================ */

static void uart_send_char(uint8_t ch)
{
    /*
     * 直接写 LINFlexD UART 发送缓冲寄存器。
     *
     * 你的库里发送完成标志是：
     *   LINFLEXD_UART_FLAG_DTF_TFF
     */
    LINFLEXD_BDRL(EVAL_COMA) = ch;

    while (RESET == linflexd_uart_flag_get(EVAL_COMA,
                                           LINFLEXD_UART_FLAG_DTF_TFF));

    linflexd_uart_flag_clear(EVAL_COMA,
                             LINFLEXD_UART_FLAG_DTF_TFF);
}


static void uart_send_string(const char *str)
{
    while (*str) {
        uart_send_char((uint8_t)(*str));
        str++;
    }
}


static void uart_send_uint(uint32_t num)
{
    char buf[12];
    int i = 0;

    if (num == 0) {
        uart_send_char('0');
        return;
    }

    while (num > 0 && i < 11) {
        buf[i++] = (char)('0' + (num % 10));
        num /= 10;
    }

    while (i > 0) {
        uart_send_char((uint8_t)buf[--i]);
    }
}


static void uart_send_float_1(float value)
{
    int32_t int_part;
    int32_t decimal_part;

    if (value < 0.0f) {
        uart_send_char('-');
        value = -value;
    }

    int_part = (int32_t)value;
    decimal_part = (int32_t)((value - (float)int_part) * 10.0f);

    uart_send_uint((uint32_t)int_part);
    uart_send_char('.');
    uart_send_uint((uint32_t)decimal_part);
}


/* ============================================================
 * 15. 工具函数
 * ============================================================ */

static float abs_float(float value)
{
    if (value < 0.0f) {
        return -value;
    }

    return value;
}


/* ============================================================
 * 16. Cache 使能
 * ============================================================ */

void cache_enable(void)
{
    SCB_EnableICache();
    SCB_EnableDCache();
}