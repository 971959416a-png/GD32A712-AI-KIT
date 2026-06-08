#include "LED.h"
#include "gd32a7xx.h"
#include "systick.h"

#include <string.h>
#include <math.h>


/* =========================
 * 1. 全局变量
 * ========================= */

uint8_t color_buffer[LED_NUM][3];

uint16_t dma_pwm_buffer[ALIGNED_BUF_SIZE] __attribute__((aligned(32)));

volatile uint8_t g_ws2812_do_detected = 0;
volatile uint8_t g_ws2812_chain_ok = 1;


/* =========================
 * 2. 矩阵映射表
 * ========================= */

/*
 * 当前映射：
 * 两块 8x8 拼成 8x16
 * 左半边 LED 0~63
 * 右半边 LED 64~127
 *
 * 注意：
 * 如果你的实际灯板是蛇形/Z字形走线，这个表要改。
 */
static const uint16_t led_map[MATRIX_ROWS][MATRIX_COLS] = {
    { 0,  1,  2,  3,  4,  5,  6,  7,   64,  65,  66,  67,  68,  69,  70,  71 },
    { 8,  9, 10, 11, 12, 13, 14, 15,   72,  73,  74,  75,  76,  77,  78,  79 },
    {16, 17, 18, 19, 20, 21, 22, 23,   80,  81,  82,  83,  84,  85,  86,  87 },
    {24, 25, 26, 27, 28, 29, 30, 31,   88,  89,  90,  91,  92,  93,  94,  95 },
    {32, 33, 34, 35, 36, 37, 38, 39,   96,  97,  98,  99, 100, 101, 102, 103 },
    {40, 41, 42, 43, 44, 45, 46, 47,  104, 105, 106, 107, 108, 109, 110, 111 },
    {48, 49, 50, 51, 52, 53, 54, 55,  112, 113, 114, 115, 116, 117, 118, 119 },
    {56, 57, 58, 59, 60, 61, 62, 63,  120, 121, 122, 123, 124, 125, 126, 127 }
};


/* =========================
 * 3. 内部函数声明
 * ========================= */

static void ws2812_gpio_config(void);
static void ws2812_timer_config(void);
static void ws2812_dma_config(void);
static void ws2812_timer_dma_trigger_config(void);

static void ws2812_update_buffer_internal(uint8_t brightness, uint8_t add_dummy);
static void ws2812_send_dma_with_len(uint32_t send_len);

static int clamp_int(int value, int min_value, int max_value);


/* =========================
 * 4. 工具函数
 * ========================= */

static int clamp_int(int value, int min_value, int max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}


/* =========================
 * 5. WS2812底层硬件初始化
 * ========================= */

static void ws2812_gpio_config(void)
{
    rcu_periph_clock_enable(RCU_GPIOE);

    gpio_mode_set(GPIOE, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_10);
    gpio_output_options_set(GPIOE, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL_2, GPIO_PIN_10);
    gpio_af_set(GPIOE, GPIO_AF_6, GPIO_PIN_10);   // TIMER19_CH0
}


static void ws2812_timer_config(void)
{
    timer_oc_parameter_struct oc;
    timer_parameter_struct para;

    rcu_periph_clock_enable(RCU_TIMER19);
    timer_deinit(TIMER19);

    timer_struct_para_init(&para);
    para.prescaler = 0;
    para.alignedmode = TIMER_COUNTER_EDGE;
    para.counterdirection = TIMER_COUNTER_UP;
    para.period = WS2812_PERIOD;
    para.clockdivision = TIMER_CKDIV_DIV1;
    timer_init(TIMER19, &para);

    timer_channel_output_struct_para_init(&oc);
    oc.outputstate = TIMER_CCX_ENABLE;
    oc.ocpolarity  = TIMER_OC_POLARITY_HIGH;
    oc.ocidlestate = TIMER_OC_IDLE_STATE_LOW;
    timer_channel_output_config(TIMER19, TIMER_CH_0, &oc);

    timer_channel_output_mode_config(TIMER19, TIMER_CH_0, TIMER_OC_MODE_PWM0);
    timer_channel_output_shadow_config(TIMER19, TIMER_CH_0, TIMER_OC_SHADOW_ENABLE);
    timer_auto_reload_shadow_enable(TIMER19);

    timer_primary_output_config(TIMER19, ENABLE);
}


static void ws2812_dma_config(void)
{
    dma_single_data_parameter_struct dma_init_struct;

    rcu_periph_clock_enable(RCU_DMA1);
    rcu_periph_clock_enable(RCU_DMAMUX);

    dma_deinit(DMA1, DMA_CH1);
    dma_single_data_para_struct_init(&dma_init_struct);

    dma_init_struct.periph_addr  = (uint32_t)&TIMER_CH0CV(TIMER19);
    dma_init_struct.memory0_addr = (uint32_t)dma_pwm_buffer;
    dma_init_struct.direction    = DMA_MEMORY_TO_PERIPH;
    dma_init_struct.number       = RAW_BUF_SIZE_CHECK;
    dma_init_struct.periph_inc   = DMA_PERIPH_INCREASE_DISABLE;
    dma_init_struct.memory_inc   = DMA_MEMORY_INCREASE_ENABLE;
    dma_init_struct.periph_memory_width = DMA_PERIPH_WIDTH_16BIT;
    dma_init_struct.priority     = DMA_PRIORITY_ULTRA_HIGH;

    dma_single_data_mode_init(DMA1, DMA_CH1, &dma_init_struct);

    dmamux_request_id_config(DMAMUX_MUXCH9, DMA_REQUEST_TIMER19_CH0);
}


static void ws2812_timer_dma_trigger_config(void)
{
    timer_dma_enable(TIMER19, TIMER_DMA_CH0D);
}


void ws2812_init(void)
{
    ws2812_gpio_config();
    ws2812_timer_config();
    ws2812_dma_config();
    ws2812_timer_dma_trigger_config();

#if WS2812_USE_DO_CHECK
    ws2812_do_check_init();
#endif
}


void ws2812_init_and_fill(uint8_t r, uint8_t g, uint8_t b)
{
    ws2812_init();
    ws2812_fill(r, g, b);
    ws2812_refresh(255);
    delay_1ms(20);
}

/* =========================
 * 6. 基础灯光控制
 * ========================= */

void set_led_color(uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if (index >= LED_NUM) {
        return;
    }

    color_buffer[index][0] = r;
    color_buffer[index][1] = g;
    color_buffer[index][2] = b;
}


void set_matrix_led(uint8_t row, uint8_t col, uint8_t r, uint8_t g, uint8_t b)
{
    if (row < 1 || row > MATRIX_ROWS || col < 1 || col > MATRIX_COLS) {
        return;
    }

    uint16_t led_idx = led_map[row - 1][col - 1];

    set_led_color(led_idx, r, g, b);
}


void ws2812_all_off(void)
{
    ws2812_fill(0, 0, 0);
}


void ws2812_fill(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint16_t i = 0; i < LED_NUM; i++) {
        set_led_color(i, r, g, b);
    }
}


void ws2812_light_one(uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
    ws2812_all_off();

    if (index < LED_NUM) {
        set_led_color(index, r, g, b);
    }

    ws2812_refresh(255);
}


/* =========================
 * 7. WS2812数据编码
 * ========================= */

static void ws2812_update_buffer_internal(uint8_t brightness, uint8_t add_dummy)
{
    uint32_t dma_idx = 0;
    uint8_t grb[3];

    memset(dma_pwm_buffer, 0, sizeof(dma_pwm_buffer));

    /*
     * 真实128颗灯
     */
    for (uint16_t i = 0; i < LED_NUM; i++) {

        /*
         * WS2812B 数据顺序是 GRB
         * brightness 建议范围：0~255
         */
        grb[0] = (uint8_t)(((uint16_t)color_buffer[i][1] * brightness) >> 8);  // G
        grb[1] = (uint8_t)(((uint16_t)color_buffer[i][0] * brightness) >> 8);  // R
        grb[2] = (uint8_t)(((uint16_t)color_buffer[i][2] * brightness) >> 8);  // B

        for (uint8_t c = 0; c < 3; c++) {
            for (uint8_t bit = 0; bit < 8; bit++) {
                dma_pwm_buffer[dma_idx++] =
                    (grb[c] & (0x80 >> bit)) ? WS2812_1 : WS2812_0;
            }
        }
    }

    /*
     * 第129颗虚拟灯数据
     * 作用：让最后一颗真实灯的DO输出波形，方便GD32检测数据链是否通到最后
     */
    if (add_dummy) {

        grb[0] = 0xFF;  // G
        grb[1] = 0x00;  // R
        grb[2] = 0xFF;  // B

        for (uint8_t c = 0; c < 3; c++) {
            for (uint8_t bit = 0; bit < 8; bit++) {
                dma_pwm_buffer[dma_idx++] =
                    (grb[c] & (0x80 >> bit)) ? WS2812_1 : WS2812_0;
            }
        }
    }

    /*
     * 剩余部分保持0，用作RESET低电平
     */
}


void ws2812_update_buffer(uint8_t brightness)
{
    ws2812_update_buffer_internal(brightness, 0);
}


/* =========================
 * 8. DMA发送
 * ========================= */

static void ws2812_send_dma_with_len(uint32_t send_len)
{
    if (send_len > ALIGNED_BUF_SIZE) {
        send_len = ALIGNED_BUF_SIZE;
    }

    timer_disable(TIMER19);
    dma_channel_disable(DMA1, DMA_CH1);

    /*
     * 发送前拉低，确保WS2812复位
     */
    gpio_mode_set(GPIOE, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_10);
    gpio_bit_reset(GPIOE, GPIO_PIN_10);
    delay_1ms(1);

    /*
     * 切回TIMER19_CH0复用输出
     */
    gpio_mode_set(GPIOE, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_10);
    gpio_af_set(GPIOE, GPIO_AF_6, GPIO_PIN_10);

    dma_flag_clear(DMA1, DMA_CH1, DMA_FLAG_FTF);
    dma_flag_clear(DMA1, DMA_CH1, DMA_FLAG_HTF);

    /*
     * DCache开启时，DMA发送前必须Clean
     */
    SCB_CleanDCache_by_Addr((uint32_t *)dma_pwm_buffer, sizeof(dma_pwm_buffer));

    dma_transfer_number_config(DMA1, DMA_CH1, send_len);

    timer_counter_value_config(TIMER19, 0);
    timer_channel_output_pulse_value_config(TIMER19, TIMER_CH_0, 0);
    timer_event_software_generate(TIMER19, TIMER_EVENT_SRC_UPG);

    dma_channel_enable(DMA1, DMA_CH1);
    timer_enable(TIMER19);

    while (RESET == dma_flag_get(DMA1, DMA_CH1, DMA_FLAG_FTF));

    timer_disable(TIMER19);
    dma_channel_disable(DMA1, DMA_CH1);

    gpio_mode_set(GPIOE, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_10);
    gpio_bit_reset(GPIOE, GPIO_PIN_10);
}


void ws2812_send_dma(void)
{
    ws2812_send_dma_with_len(RAW_BUF_SIZE_NORMAL);
}


void ws2812_refresh(uint8_t brightness)
{
    ws2812_update_buffer(brightness);
    ws2812_send_dma();
}

/* =========================
 * 9. 最后一颗DO检测
 * ========================= */

void ws2812_do_check_init(void)
{
#if WS2812_USE_DO_CHECK

    rcu_periph_clock_enable(WS2812_DO_GPIO_CLK);
    rcu_periph_clock_enable(RCU_SYSCFG);

    gpio_mode_set(WS2812_DO_GPIO_PORT,
                  GPIO_MODE_INPUT,
                  GPIO_PUPD_PULLDOWN,
                  WS2812_DO_GPIO_PIN);

    syscfg_exti_line_config(WS2812_DO_EXTI_PORT_SOURCE,
                            WS2812_DO_EXTI_PIN_SOURCE);

    exti_init(WS2812_DO_EXTI_LINE,
              EXTI_INTERRUPT,
              EXTI_TRIG_BOTH);

    exti_interrupt_flag_clear(WS2812_DO_EXTI_LINE);

    nvic_irq_enable(WS2812_DO_EXTI_IRQn, 2U, 0U);

#endif
}


/*
 * 如果你用的是 PB0，这个中断函数名就是 EXTI0_IRQHandler
 * 如果你换成其他引脚，中断函数也要对应修改
 */
volatile uint8_t  g_pb0_edge_detected = 0;
volatile uint32_t g_pb0_edge_count = 0;

#if 0
void EXTI0_IRQHandler(void)
{
    if (RESET != exti_interrupt_flag_get(EXTI_0)) {
        g_pb0_edge_detected = 1;
        g_pb0_edge_count++;

        /*
         * 如果你原来 LED.c 里用的是这个变量，也一起保留
         */
        g_ws2812_do_detected = 1;

        exti_interrupt_flag_clear(EXTI_0);
    }
}
#endif


/*
 * 刷新灯板，同时检测最后DO有没有波形
 *
 * 返回：
 * 1：数据链通到最后
 * 0：最后DO无波形，数据链可能断路
 */
uint8_t ws2812_send_and_check_last_do(uint8_t brightness)
{
#if WS2812_USE_DO_CHECK

    g_ws2812_do_detected = 0;

    /*
     * 生成：128颗真实灯 + 1颗虚拟灯
     */
    ws2812_update_buffer_internal(brightness, 1);

    /*
     * 发送129颗灯的数据
     */
    ws2812_send_dma_with_len(RAW_BUF_SIZE_CHECK);

    if (g_ws2812_do_detected) {
        g_ws2812_chain_ok = 1;
    } else {
        g_ws2812_chain_ok = 0;
    }

    return g_ws2812_chain_ok;

#else

    ws2812_refresh(brightness);
    g_ws2812_chain_ok = 1;
    return 1;

#endif
}

/* =========================
 * 10. 矩阵区域控制
 * ========================= */

void black_rect(uint8_t row_start, uint8_t row_end,
                uint8_t col_start, uint8_t col_end)
{
    row_start = clamp_int(row_start, 1, MATRIX_ROWS);
    row_end   = clamp_int(row_end,   1, MATRIX_ROWS);
    col_start = clamp_int(col_start, 1, MATRIX_COLS);
    col_end   = clamp_int(col_end,   1, MATRIX_COLS);

    if (row_start > row_end) {
        uint8_t t = row_start;
        row_start = row_end;
        row_end = t;
    }

    if (col_start > col_end) {
        uint8_t t = col_start;
        col_start = col_end;
        col_end = t;
    }

    for (uint8_t row = row_start; row <= row_end; row++) {
        for (uint8_t col = col_start; col <= col_end; col++) {
            set_matrix_led(row, col, 0, 0, 0);
        }
    }
}


/* =========================
 * 11. 自检函数
 * ========================= */

void ws2812_self_test_single_color(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint16_t i = 0; i < LED_NUM; i++) {
        ws2812_light_one(i, r, g, b);
        delay_1ms(120);
    }

    ws2812_all_off();
    ws2812_refresh(255);
}


void ws2812_self_test_rgb(void)
{
    ws2812_self_test_single_color(255, 0, 0);
    delay_1ms(300);

    ws2812_self_test_single_color(0, 255, 0);
    delay_1ms(300);

    ws2812_self_test_single_color(0, 0, 255);
    delay_1ms(300);

    ws2812_self_test_single_color(255, 255, 255);
    delay_1ms(300);

    ws2812_all_off();
    ws2812_refresh(255);
}

/* =========================
 * 12. ADB矩阵大灯控制
 * ========================= */

void update_adb_by_physics(ObjectBoundary boundary)
{
    uint8_t background = 25;

    /*
     * 1. 全部先点亮暗白光
     */
    ws2812_fill(background, background, background);

    /*
     * 2. 根据距离设置安全余量
     */
    float h_margin;
    float v_margin;

    if (boundary.distance < 5000.0f) {
        h_margin = 3.0f;
        v_margin = 2.5f;
    } else if (boundary.distance < 12000.0f) {
        h_margin = 2.0f;
        v_margin = 1.8f;
    } else if (boundary.distance < 25000.0f) {
        h_margin = 1.2f;
        v_margin = 1.0f;
    } else {
        h_margin = 0.6f;
        v_margin = 0.5f;
    }

    /*
     * 3. 对向来车左侧额外加余量
     */
    float center_angle = (boundary.left_angle + boundary.right_angle) * 0.5f;

    float left_margin  = h_margin;
    float right_margin = h_margin;

    if (center_angle < 0.0f) {
        left_margin  = h_margin * 1.8f;
        right_margin = h_margin * 1.2f;
    }

    /*
     * 4. 扩展后的遮挡角度
     */
    float left_angle   = boundary.left_angle  - left_margin;
    float right_angle  = boundary.right_angle + right_margin;

    float top_angle    = boundary.top_angle    + v_margin;
    float bottom_angle = boundary.bottom_angle - v_margin;

    /*
     * 5. 水平角度映射到列 1~16
     */
    float deg_per_col = LIGHT_TOTAL_FOV / MATRIX_COLS;

    float col_start_f = (left_angle  - LIGHT_LEFT_EDGE_ANG) / deg_per_col;
    float col_end_f   = (right_angle - LIGHT_LEFT_EDGE_ANG) / deg_per_col;

    int col_start = (int)floorf(col_start_f) + 1;
    int col_end   = (int)ceilf(col_end_f);

    col_start = clamp_int(col_start, 1, MATRIX_COLS);
    col_end   = clamp_int(col_end,   1, MATRIX_COLS);

    if (col_start > col_end) {
        int t = col_start;
        col_start = col_end;
        col_end = t;
    }

    /*
     * 6. 垂直角度映射到行 1~8
     */
    float deg_per_row = LIGHT_VERTICAL_FOV / MATRIX_ROWS;

    float row_start_f = (LIGHT_TOP_EDGE_ANG - top_angle) / deg_per_row;
    float row_end_f   = (LIGHT_TOP_EDGE_ANG - bottom_angle) / deg_per_row;

    int row_start = (int)floorf(row_start_f) + 1;
    int row_end   = (int)ceilf(row_end_f);

    row_start = clamp_int(row_start, 1, MATRIX_ROWS);
    row_end   = clamp_int(row_end,   1, MATRIX_ROWS);

    if (row_start > row_end) {
        int t = row_start;
        row_start = row_end;
        row_end = t;
    }

    /*
     * 7. 熄灭目标区域
     */
    black_rect((uint8_t)row_start,
               (uint8_t)row_end,
               (uint8_t)col_start,
               (uint8_t)col_end);

    /*
     * 8. 刷新灯板
     *
     * 开启DO检测时：
     * 自动多发第129颗虚拟灯，同时检测最后DO
     *
     * 关闭DO检测时：
     * 正常刷新128颗灯
     */
#if WS2812_USE_DO_CHECK
    g_ws2812_chain_ok = ws2812_send_and_check_last_do(255);
#else
    ws2812_refresh(255);
#endif
}