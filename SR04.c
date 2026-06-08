#include "SR04.h"

/*
 * 简单软件微秒延时
 *
 * 注意：
 * 这个延时和系统主频、编译优化等级有关。
 * 如果主频不是 160MHz，需要重新微调 HCSR04_DELAY_1US_LOOP。
 */
#define HCSR04_DELAY_1US_LOOP     25U

/*
 * Echo 等待超时
 */
#define HCSR04_WAIT_HIGH_TIMEOUT  60000U
#define HCSR04_WAIT_LOW_TIMEOUT   30000U


static void hcsr04_delay_us(uint32_t us)
{
    while (us--) {
        for (volatile uint32_t i = 0; i < HCSR04_DELAY_1US_LOOP; i++) {
            __asm("nop");
        }
    }
}


void hcsr04_init(void)
{
    rcu_periph_clock_enable(HCSR04_GPIO_CLK);

    /*
     * Trig：推挽输出，默认低电平
     */
    gpio_mode_set(HCSR04_GPIO_PORT,
                  GPIO_MODE_OUTPUT,
                  GPIO_PUPD_NONE,
                  HCSR04_TRIG_PIN);

    gpio_output_options_set(HCSR04_GPIO_PORT,
                            GPIO_OTYPE_PP,
                            GPIO_OSPEED_LEVEL_2,
                            HCSR04_TRIG_PIN);

    gpio_bit_reset(HCSR04_GPIO_PORT, HCSR04_TRIG_PIN);

    /*
     * Echo：输入
     *
     * 建议使用下拉，防止 Echo 空闲时悬空抖动。
     * 如果你的模块 Echo 输出已经稳定，也可以改成 GPIO_PUPD_NONE。
     */
    gpio_mode_set(HCSR04_GPIO_PORT,
                  GPIO_MODE_INPUT,
                  GPIO_PUPD_PULLDOWN,
                  HCSR04_ECHO_PIN);
}


float hcsr04_get_distance_cm(void)
{
    uint32_t echo_time_us = 0;
    uint32_t timeout = 0;

    /*
     * 1. 确保 Trig 先保持低电平
     */
    gpio_bit_reset(HCSR04_GPIO_PORT, HCSR04_TRIG_PIN);
    hcsr04_delay_us(2);

    /*
     * 2. Trig 输出至少 10us 高电平
     */
    gpio_bit_set(HCSR04_GPIO_PORT, HCSR04_TRIG_PIN);
    hcsr04_delay_us(10);
    gpio_bit_reset(HCSR04_GPIO_PORT, HCSR04_TRIG_PIN);

    /*
     * 3. 等待 Echo 变高
     */
    timeout = HCSR04_WAIT_HIGH_TIMEOUT;

    while (gpio_input_bit_get(HCSR04_GPIO_PORT, HCSR04_ECHO_PIN) == RESET) {
        if (--timeout == 0) {
            return HCSR04_ERROR_NO_ECHO_START;
        }
    }

    /*
     * 4. 测量 Echo 高电平持续时间
     */
    timeout = HCSR04_WAIT_LOW_TIMEOUT;
    echo_time_us = 0;

    while (gpio_input_bit_get(HCSR04_GPIO_PORT, HCSR04_ECHO_PIN) == SET) {
        hcsr04_delay_us(1);
        echo_time_us++;

        if (--timeout == 0) {
            return HCSR04_ERROR_ECHO_TIMEOUT;
        }
    }

    /*
     * 5. 距离计算
     *
     * HC-SR04 常用公式：
     * distance_cm = echo_time_us / 58.0
     */
    return (float)echo_time_us / 58.0f;
}


float hcsr04_get_distance_mm(void)
{
    float distance_cm = hcsr04_get_distance_cm();

    if (distance_cm < 0.0f) {
        return distance_cm;
    }

    return distance_cm * 10.0f;
}