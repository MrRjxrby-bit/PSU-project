/*
 * ctrl.h
 *
 *  Created on: Dec 12, 2026
 *      Author: vladimirryab
 */

/**
  * ctrl.h - дискретная система стабилизации угла тангажа (метод Эйлера, T = 1 мс):
  *          автопилот + ПИД + модель объекта. Всё считается в Ctrl_Step(),
  *          которая вызывается ТОЛЬКО из TIM2_IRQHandler (ТУ, п. 2).
  */
#ifndef CTRL_H
#define CTRL_H

#include <stdint.h>

/* ---------- Период дискретизации (должен совпадать с TIM2: 72 МГц /72 /1000) ---------- */
#define CTRL_T              0.001f

/* ---------- Непрерывные параметры (таблица 1 документа) ---------- */
#define CTRL_A22           (-0.19f)
#define CTRL_A32           (-854.9f)
#define CTRL_A33           (-10.23f)
#define CTRL_A35           (410.3f)
#define CTRL_KP             21.1f
#define CTRL_KI             56.3f
#define CTRL_KD             0.01f
#define CTRL_I1             1.0f
#define CTRL_I2             0.1f

/* ---------- Ограничитель управления (в схеме SimInTech его нет) ---------- */
#ifndef CTRL_USE_LIMITER
#define CTRL_USE_LIMITER    0
#endif
#define CTRL_U_MIN         (-1000.0f)    /* a */
#define CTRL_U_MAX          1000.0f      /* b */

/* ---------- Профиль уставки ref, град (как в SimInTech) ----------
 * t = [0 2 5 10 20] - длительности участков, y = [0 10 15 5 30]:
 *   0..2 с -> 10;  2..7 с -> 15;  7..17 с -> 5;  17 с и далее -> 30 */
#define CTRL_REF_T1_MS      2000u        /* 10 -> 15 */
#define CTRL_REF_T2_MS      7000u        /* 15 -> 5  */
#define CTRL_REF_T3_MS      17000u       /* 5  -> 30 */
#define CTRL_RUN_MS         25000u       /* длительность опыта (как график в SimInTech); по таблице 37000 */

/* ---------- Индикация ШИМ на PA8 (TIM1_CH1) ---------- */
#define CTRL_PWM_FULL_SCALE 35.0f        /* угол, которому соответствует 100 % заполнения */

/* ---------- Телеметрия ---------- */
#ifndef CTRL_LOG_DECIM
#define CTRL_LOG_DECIM      10u          /* писать каждый 10-й такт = 100 Гц */
#endif

/* Один отсчёт телеметрии, все значения в тысячных долях (x1000) */
typedef struct {
    uint32_t k;        /* номер такта, мс */
    int32_t  ref;
    int32_t  theta;
    int32_t  eps;
    int32_t  u;
} CtrlSample_t;

void     Ctrl_Init(void);
void     Ctrl_RequestStart(void);                 /* запуск (или перезапуск) опыта; можно из main/USB */
uint8_t  Ctrl_IsRunning(void);
void     Ctrl_Step(void);                         /* ТОЛЬКО из TIM2_IRQHandler */
uint8_t  Ctrl_PopSample(CtrlSample_t *s);         /* из main: 1 - отсчёт получен */
void     Ctrl_GetStats(uint32_t *isr_max_cycles,  /* диагностика */
                       uint32_t *overruns,
                       uint32_t *dropped);

#endif /* CTRL_H */
