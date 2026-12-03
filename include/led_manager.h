#ifndef LED_MANAGER_H
#define LED_MANAGER_H

#include <Arduino.h>

#define LED_PIN_R 5
#define LED_PIN_G 6
#define LED_PIN_B 7
#define LED_ON_LEVEL LOW

#define BLINK_TOGGLES 6
#define BLINK_STEP_MS 120

#define COLOR_OFF 0
#define COLOR_RED 1
#define COLOR_GREEN 2
#define COLOR_BLUE 3

void led_init();
void led_update();

void led_setRed();
void led_setGreen();
void led_setBlue();
void led_blinkRedOnAssignment();

#endif