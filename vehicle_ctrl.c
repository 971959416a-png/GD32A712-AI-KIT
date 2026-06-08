#include "vehicle_ctrl.h"

uint32_t adc_value[2];
ErrStatus status0 = ERROR, status1 = ERROR;



/*!
    \brief      configure RCU peripheral
    \param[in]  none
    \param[out] none
    \retval     none
*/


void rcu_config(void)
{
    /* enable GPIOD clock */
    rcu_periph_clock_enable(RCU_GPIOD);
    /* enable GPIOI clock */
    rcu_periph_clock_enable(RCU_GPIOI);
    /* enable ADC clock */
    rcu_periph_clock_enable(RCU_ADC0);
    rcu_periph_clock_enable(RCU_ADC1);
    /* config ADC clock */
    rcu_adc_clock_config(RCU_ADCSRC_HCLK, RCU_CKADC_DIV10);
    /* enable trigsel clock */
    rcu_periph_clock_enable(RCU_TRIGSEL);
    /* enable timer1 clock */
    rcu_periph_clock_enable(RCU_TIMER1);
}

/*!
    \brief      configure the GPIO peripheral
    \param[in]  none
    \param[out] none
    \retval     none
*/
void gpio_config(void)
{
    /* config the PD11 as analog mode */
    gpio_mode_set(GPIOD, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, GPIO_PIN_11);
    /* config the PI10 as analog mode */
    gpio_mode_set(GPIOI, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, GPIO_PIN_10);
}

/*!
    \brief      configure the TIMER peripheral
    \param[in]  none
    \param[out] none
    \retval     none
*/
void timer_config(void)
{
    timer_oc_parameter_struct timer_ocintpara;
    timer_parameter_struct timer_initpara;
    
    timer_channel_output_struct_para_init(&timer_ocintpara);
    
    timer_deinit(TIMER1);
    /* TIMER1 configuration */
    timer_initpara.prescaler         = 1599;
    timer_initpara.alignedmode       = TIMER_COUNTER_EDGE;
    timer_initpara.counterdirection  = TIMER_COUNTER_UP;
    timer_initpara.period            = 9999;
    timer_initpara.clockdivision     = TIMER_CKDIV_DIV1;
    timer_initpara.repetitioncounter = 0;
    timer_init(TIMER1, &timer_initpara);

    /* CH1 configuration in PWM mode1 */
    timer_ocintpara.ocpolarity  = TIMER_OC_POLARITY_HIGH;
    timer_ocintpara.outputstate = TIMER_CCX_ENABLE;
    timer_channel_output_config(TIMER1, TIMER_CH_1, &timer_ocintpara);

    timer_channel_output_pulse_value_config(TIMER1, TIMER_CH_1, 3999);
    timer_channel_output_mode_config(TIMER1, TIMER_CH_1, TIMER_OC_MODE_PWM1);
    timer_channel_output_shadow_config(TIMER1, TIMER_CH_1, TIMER_OC_SHADOW_DISABLE);
}

/*!
    \brief      configure the ADC peripheral
    \param[in]  none
    \param[out] none
    \retval     none
*/
void adc_config(void)
{
    /* reset ADC */
    adc_deinit(ADC0);
    adc_deinit(ADC1);

    /* ADC mode config */
    adc_mode_config(ADC_DUAL_ROUTINE_PARALLEL);
    /* ADC data alignment config */
    adc_data_alignment_config(ADC0, ADC_DATAALIGN_RIGHT);
    adc_data_alignment_config(ADC1, ADC_DATAALIGN_RIGHT);

    /* ADC channel length config */
    adc_channel_length_config(ADC0, ADC_ROUTINE_SEQUENCE, 1U);
    adc_channel_length_config(ADC1, ADC_ROUTINE_SEQUENCE, 1U);

    /* ADC routine sequence channel config */
    adc_sequence_channel_config(ADC0, ADC_ROUTINE_SEQUENCE, 0, 1, 20);
    adc_sequence_channel_config(ADC1, ADC_ROUTINE_SEQUENCE, 0, 9, 20);

    /* ADC trigger config */
    adc_external_trigger_config(ADC0, ADC_ROUTINE_SEQUENCE, ADC_EXTERNAL_TRIGGER_RISING_EDGE);
    adc_external_trigger_config(ADC1, ADC_ROUTINE_SEQUENCE, ADC_EXTERNAL_TRIGGER_DISABLE);
    /* clear the ADC flag */
    adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EORC);
    /* enable ADC interrupt */
    adc_interrupt_enable(ADC0, ADC_INSERTED_SEQUENCE_NONE, ADC_INT_EORCIE);

    /* enable ADC interface */
    adc_enable(ADC0);
    delay_1ms(1U);

    /* ADC calibration mode config */
    adc_calibration_mode_config(ADC0, ADC_CALIBRATION_OFFSET);
    /* ADC calibration number */
    adc_calibration_number(ADC0, ADC_CALIBRATION_NUM7);
    
    /* ADC0 calibration */
    status0 = adc_calibration_enable(ADC0);
    
    /* enable ADC interface */
    adc_enable(ADC1);
    delay_1ms(1U);

    /* ADC calibration mode config */
    adc_calibration_mode_config(ADC1, ADC_CALIBRATION_OFFSET);
    /* ADC calibration number */
    adc_calibration_number(ADC1, ADC_CALIBRATION_NUM7);
    
    /* ADC1 calibration */
    status1 = adc_calibration_enable(ADC1);
}

/**
    \brief      configure the nested vectored interrupt controller
    \param[in]  none
    \param[out] none
    \retval     none
  */
void nvic_config(void)
{
    nvic_priority_group_set(NVIC_PRIGROUP_PRE1_SUB3);
    nvic_irq_enable(ADC0_IRQn, 1, 1);
}

/*!
    \brief      configure the TRIGSEL peripheral
    \param[in]  none
    \param[out] none
    \retval     none
*/
void trigsel_config(void)
{
    trigsel_init(TRIGSEL_OUTPUT_ADC0_ROUTRG, TRIGSEL_INPUT_TIMER1_CH1);
}


/*!
    \brief      初始化所有车辆底层硬件
*/
void vehicle_hardware_init(void) 
{
    /* 这些配置代码，开机干一次就够了！ */
    rcu_config();
    //systick_config();
    gpio_config();
    nvic_config();
    timer_config();
    adc_config();
    
    if((SUCCESS == status0)&&(SUCCESS == status1)){
        trigsel_config();
        timer_primary_output_config(TIMER1,ENABLE);
        timer_enable(TIMER1);
    }
   // gd_eval_com_init(EVAL_COMA);
}

struct vechile get_vechile_ctrl_val(void){
		struct vechile my_vechile = {
			.steer_raw = 0,
			.throttle_raw = 0,
			.system_fault = 0,
			.throttle_percent = 0,
			.steer_angle = 0,
		};
		
		
		my_vechile.steer_raw = adc_value[0] & 0x0FFF;    // ADC0: 方向盘
    my_vechile.throttle_raw = adc_value[1] & 0x0FFF; // ADC1: 油门
		 // ==================== 油门逻辑计算 ====================
        if (my_vechile.throttle_raw < 410 || my_vechile.throttle_raw > 3685) {
            my_vechile.system_fault = 1; // 油门传感器断线或短路 (<0.5V 或 >4.5V)
        } else if (my_vechile.throttle_raw <= 655) {
            my_vechile.throttle_percent = 0;
        } else if (my_vechile.throttle_raw >= 3440) {
            my_vechile.throttle_percent = 100;
        } else {
            my_vechile.throttle_percent = (my_vechile.throttle_raw - 655) * 100 / (3440 - 655);
        }

        // ==================== 方向盘逻辑计算 ====================
        if (my_vechile.steer_raw < 410 || my_vechile.steer_raw > 3685) {
            my_vechile.system_fault = 1; // 方向盘传感器断线或短路
        } else if (my_vechile.steer_raw >= 1966 && my_vechile.steer_raw <= 2130) {
            my_vechile.steer_angle = 0;  // 2.4V~2.6V 居中死区
        } else if (my_vechile.steer_raw < 1966) {
            // 左打 (0.6V ~ 2.4V 映射到 -450° ~ 0°)
            if(my_vechile.steer_raw < 491) my_vechile.steer_raw = 491; // 限制最小值为0.6V
            my_vechile.steer_angle = (my_vechile.steer_raw - 1966) * 450 / (1966 - 491); 
        } else {
            // 右打 (2.6V ~ 4.4V 映射到 0° ~ 450°)
            if(my_vechile.steer_raw > 3604) my_vechile.steer_raw = 3604; // 限制最大值为4.4V
            my_vechile.steer_angle = (my_vechile.steer_raw - 2130) * 450 / (3604 - 2130);
        }
		return my_vechile;
		
}