/*
 * button.c
 *
 *  Created on: Dec 12, 2026
 *      Author: vladimirryab
 */
#include "button.h"
#include "ctrl.h"
#include "main.h"

/* Кнопка запуска. На стенде SW2 -> PA10 (перемычка JSW2 установлена, J7 в положении GND:
 * нажатие = низкий уровень, вход с подтяжкой к питанию).
 * Берём макросы из метки пина в .ioc (START_BTN или SW2); если меток нет - PA10. */
#if defined(START_BTN_Pin)
  /* макросы уже есть в main.h */
#elif defined(SW2_Pin)
  #define START_BTN_GPIO_Port  SW2_GPIO_Port
  #define START_BTN_Pin        SW2_Pin
#else
  #define START_BTN_GPIO_Port  GPIOA
  #define START_BTN_Pin        GPIO_PIN_10
#endif

#define BTN_ACTIVE_LEVEL     GPIO_PIN_RESET
#define BTN_RELEASED_LEVEL   GPIO_PIN_SET
#define BTN_DEBOUNCE_MS      30u

void Button_Poll(void)
{
    static GPIO_PinState stable   = BTN_RELEASED_LEVEL;
    static GPIO_PinState last_raw = BTN_RELEASED_LEVEL;
    static uint32_t      t_change = 0u;

    const GPIO_PinState raw = HAL_GPIO_ReadPin(START_BTN_GPIO_Port, START_BTN_Pin);
    const uint32_t      now = HAL_GetTick();

    if (raw != last_raw) {
        last_raw = raw;                       /* уровень сменился - ждём, пока устоится */
        t_change = now;
    } else if ((raw != stable) && ((now - t_change) >= BTN_DEBOUNCE_MS)) {
        stable = raw;
        if (stable == BTN_ACTIVE_LEVEL) {
            Ctrl_RequestStart();              /* нажатие: старт (повторное нажатие - перезапуск) */
        }
    }
}
