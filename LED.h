#ifndef LED_H
#define LED_H

#include "gd32a7xx.h"
#include "Yolo_Distance.h"

/* =========================
 * 1. WS2812 基本参数
 * ========================= */

#define LED_NUM             128
#define LED_NUM_CHECK       129      // 128颗真实灯 + 1颗虚拟灯，用于最后DO检测
#define BITS_PER_LED        24
#define RESET_SLOTS         1000

/*
 * 正常发送长度：128颗灯
 * DO检测发送长度：129颗灯
 */
#define RAW_BUF_SIZE_NORMAL     ((LED_NUM       * BITS_PER_LED) + RESET_SLOTS)
#define RAW_BUF_SIZE_CHECK      ((LED_NUM_CHECK * BITS_PER_LED) + RESET_SLOTS)

/*
 * DMA缓冲区长度
 * 必须 >= RAW_BUF_SIZE_CHECK
 */
#define ALIGNED_BUF_SIZE        RAW_BUF_SIZE_CHECK

/*
 * WS2812定时器参数
 * 注意：这三个值要按你当前 TIMER19 实际频率来定
 */
#define WS2812_PERIOD           199
#define WS2812_0                60
#define WS2812_1                140


/* =========================
 * 2. 矩阵大灯物理参数
 * ========================= */

#define MATRIX_ROWS             8
#define MATRIX_COLS             16

#define LIGHT_LEFT_EDGE_ANG     -20.0f
#define LIGHT_RIGHT_EDGE_ANG     20.0f
#define LIGHT_TOTAL_FOV         (LIGHT_RIGHT_EDGE_ANG - LIGHT_LEFT_EDGE_ANG)

#define LIGHT_TOP_EDGE_ANG       10.0f
#define LIGHT_BOTTOM_EDGE_ANG   -10.0f
#define LIGHT_VERTICAL_FOV      (LIGHT_TOP_EDGE_ANG - LIGHT_BOTTOM_EDGE_ANG)


/* =========================
 * 3. 最后一颗DO检测开关
 * ========================= */

/*
 * 1：开启最后DO检测
 * 0：关闭最后DO检测
 */
#define WS2812_USE_DO_CHECK     1

/*
 * 最后一颗 WS2812B DO 回接到 GD32A7 PB0
 * 如果你不用 PB0，可以在这里改
 */
#define WS2812_DO_GPIO_CLK              RCU_GPIOB
#define WS2812_DO_GPIO_PORT             GPIOB
#define WS2812_DO_GPIO_PIN              GPIO_PIN_0

#define WS2812_DO_EXTI_LINE             EXTI_0
#define WS2812_DO_EXTI_IRQn             EXTI0_IRQn
#define WS2812_DO_EXTI_PORT_SOURCE      EXTI_SOURCE_GPIOB
#define WS2812_DO_EXTI_PIN_SOURCE       EXTI_SOURCE_PIN0



extern volatile uint8_t  g_pb0_edge_detected;
extern volatile uint32_t g_pb0_edge_count;
extern volatile uint8_t g_ws2812_do_detected;
extern volatile uint8_t g_ws2812_chain_ok;
/* =========================
 * 4. 对外状态变量
 * ========================= */

/*
 * 1：最后DO检测到波形，数据链正常
 * 0：最后DO未检测到波形，数据链可能断路
 */
extern volatile uint8_t g_ws2812_chain_ok;


/* =========================
 * 5. 对外函数接口
 * ========================= */

/* 初始化 */
void ws2812_init(void);
void ws2812_init_and_fill(uint8_t r, uint8_t g, uint8_t b);

/* 基础控制 */
void set_led_color(uint16_t index, uint8_t r, uint8_t g, uint8_t b);
void set_matrix_led(uint8_t row, uint8_t col, uint8_t r, uint8_t g, uint8_t b);

void ws2812_all_off(void);
void ws2812_fill(uint8_t r, uint8_t g, uint8_t b);
void ws2812_light_one(uint16_t index, uint8_t r, uint8_t g, uint8_t b);

/* 刷新 */
void ws2812_update_buffer(uint8_t brightness);
void ws2812_send_dma(void);
void ws2812_refresh(uint8_t brightness);

/* DO检测 */
void ws2812_do_check_init(void);
uint8_t ws2812_send_and_check_last_do(uint8_t brightness);

/* 自检 */
void ws2812_self_test_single_color(uint8_t r, uint8_t g, uint8_t b);
void ws2812_self_test_rgb(void);

/* ADB控制 */
void black_rect(uint8_t row_start, uint8_t row_end,
                uint8_t col_start, uint8_t col_end);

void update_adb_by_physics(ObjectBoundary boundary);

#endif