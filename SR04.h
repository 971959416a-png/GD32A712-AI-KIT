#ifndef SR04_H
#define SR04_H

#include "gd32a7xx.h"

/* PA7 = Trig, PA6 = Echo */
#define HCSR04_GPIO_CLK      RCU_GPIOA
#define HCSR04_GPIO_PORT     GPIOA

#define HCSR04_TRIG_PIN      GPIO_PIN_7
#define HCSR04_ECHO_PIN      GPIO_PIN_6

#define HCSR04_ERROR_NO_ECHO_START   (-1.0f)
#define HCSR04_ERROR_ECHO_TIMEOUT    (-2.0f)

void hcsr04_init(void);
float hcsr04_get_distance_cm(void);
float hcsr04_get_distance_mm(void);

#endif