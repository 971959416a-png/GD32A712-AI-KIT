#ifndef vehicle_ctrl_H
#define vehicle_ctrl_H

#include "gd32a7xx.h"
#include "gd32a712_evb.h"
#include "systick.h"

//extern uint32_t adc_value[2];
//ErrStatus status0 = ERROR, status1 = ERROR;

struct vechile{
	int steer_raw;
	int throttle_raw;
	int system_fault;
	int throttle_percent;
	int steer_angle;
};

/* configure the different system clocks */
void rcu_config(void);
/* configure the nested vectored interrupt controller */
void nvic_config(void);
/* configure the GPIO peripheral */
void gpio_config(void);
/* configure the TIMER peripheral */
void timer_config(void);
/* configure the TRIGSEL peripheral */
void trigsel_config(void);
/* configure the ADC peripheral */
void adc_config(void);
/* enable the CPU cache */
void cache_enable(void);

void vehicle_hardware_init(void) ;
struct vechile get_vechile_ctrl_val(void);
#endif