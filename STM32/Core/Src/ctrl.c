/*
 * ctrl.c
 *
 *  Created on: Dec 12, 2026
 *      Author: vladimirryab
 */
#include "ctrl.h"
#include "main.h"

extern TIM_HandleTypeDef htim1;   /* ШИМ PA8 */
extern TIM_HandleTypeDef htim2;   /* такт 1 кГц */

/* ---------- Коэффициенты дискретной модели (формулы (7), (9), (21)-(25) документа) ---------- */
#define C_A11   (1.0f + CTRL_T * CTRL_A22)      /* 0.99981 */
#define C_A12   (CTRL_T)                         /* 0.001   */
#define C_A21   (CTRL_T * CTRL_A32)              /* -0.8549 */
#define C_A22   (1.0f + CTRL_T * CTRL_A33)       /* 0.98977 */
#define C_B2    (CTRL_T * CTRL_A35)              /* 0.4103  */
#define C_KIT   (CTRL_KI * CTRL_T)               /* 0.0563  */
#define C_KDT   (CTRL_KD / CTRL_T)               /* 10      */

/* ---------- Состояния (задержки 1/z на схеме SimInTech) ---------- */
static float    s_alpha;     /* a    */
static float    s_wz;        /* w_z  */
static float    s_theta;     /* v    */
static float    s_ui;        /* выход интегрирующей ветви */
static float    s_eps_prev;  /* eps[k-1] для дифф. ветви  */
static uint32_t s_tick;      /* такт, мс от начала прогона */

/* ---------- Кольцевой буфер ISR -> main ---------- */
#define RING_SIZE 64u                            /* степень двойки */
static CtrlSample_t     s_ring[RING_SIZE];
static volatile uint32_t s_head, s_tail;

/* ---------- Диагностика ---------- */
static volatile uint32_t s_isr_max, s_overruns, s_dropped;

/* ---------- Управление опытом ---------- */
static volatile uint8_t s_start_req;   /* main/USB -> ISR */
static volatile uint8_t s_running;     /* ISR -> main     */

static void StateReset(void)
{
    s_alpha = 0.0f; s_wz = 0.0f; s_theta = 0.0f;
    s_ui = 0.0f;    s_eps_prev = 0.0f;
    s_tick = 0u;
}

void Ctrl_Init(void)
{
    StateReset();
    s_head = s_tail = 0u;
    s_isr_max = s_overruns = s_dropped = 0u;
    s_start_req = 0u;
    s_running = 0u;                    /* ждём нажатия кнопки */

    /* счётчик тактов ядра для замера времени расчёта */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

void Ctrl_RequestStart(void) { s_start_req = 1u; }
uint8_t Ctrl_IsRunning(void) { return s_running; }

static float RefProfile(uint32_t tick_ms)
{
    if (tick_ms < CTRL_REF_T1_MS) return 10.0f;
    if (tick_ms < CTRL_REF_T2_MS) return 15.0f;
    if (tick_ms < CTRL_REF_T3_MS) return 5.0f;
    return 30.0f;
}

static void PushSample(float ref, float eps, float u)
{
    uint32_t next = (s_head + 1u) & (RING_SIZE - 1u);
    if (next == s_tail) { s_dropped++; return; }       /* буфер полон */

    CtrlSample_t *p = &s_ring[s_head];
    p->k     = s_tick;
    p->ref   = (int32_t)(ref     * 1000.0f);
    p->theta = (int32_t)(s_theta * 1000.0f);
    p->eps   = (int32_t)(eps     * 1000.0f);
    p->u     = (int32_t)(u       * 1000.0f);
    __DMB();
    s_head = next;
}

void Ctrl_Step(void)
{
    /* Запрос запуска обрабатывается здесь: он приходит из main/USB, которые ниже по приоритету */
    if (s_start_req != 0u) {
        s_start_req = 0u;
        StateReset();
        s_running = 1u;
    }
    if (s_running == 0u) return;       /* опыт не идёт: ничего не считаем */

    const uint32_t t0 = DWT->CYCCNT;

    /* 1. Автопилот: eps[k] = ref - i1*theta[k] - i2*w_z[k] */
    const float ref = RefProfile(s_tick);
    const float eps = ref - CTRL_I1 * s_theta - CTRL_I2 * s_wz;

    /* 2. ПИД, параллельная форма схемы SimInTech (эквивалент разностного уравнения (22)) */
    s_ui += C_KIT * eps;                                   /* И: ui[k] = ui[k-1] + Ki*T*eps[k] */
    const float u = CTRL_KP * eps + s_ui + C_KDT * (eps - s_eps_prev);
    s_eps_prev = eps;

    /* 3. Ограничитель (по умолчанию выключен) */
    float d = u;
#if CTRL_USE_LIMITER
    if (d < CTRL_U_MIN) d = CTRL_U_MIN;
    if (d > CTRL_U_MAX) d = CTRL_U_MAX;
#endif

    /* 4. Телеметрия и индикация по состоянию theta[k] */
    if ((s_tick % CTRL_LOG_DECIM) == 0u) PushSample(ref, eps, d);

    float duty = s_theta / CTRL_PWM_FULL_SCALE;
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 1.0f) duty = 1.0f;
    const uint32_t ccr = (uint32_t)(duty * (float)(__HAL_TIM_GET_AUTORELOAD(&htim1) + 1u));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr);

    /* 5. Объект (формулы (9)): правая часть берёт состояния такта k */
    const float alpha_n = C_A11 * s_alpha + C_A12 * s_wz;
    const float wz_n    = C_A21 * s_alpha + C_A22 * s_wz + C_B2 * d;
    const float theta_n = s_theta + C_A12 * s_wz;
    s_alpha = alpha_n;
    s_wz    = wz_n;
    s_theta = theta_n;

    /* 6. Время опыта: по окончании останавливаемся и гасим ШИМ */
    s_tick++;
    if (s_tick >= CTRL_RUN_MS) {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0u);
        s_running = 0u;                                    /* ставится ПОСЛЕ последнего PushSample */
    }

    /* 7. Диагностика: время расчёта и пропуск такта (UIF снова выставлен -> шаг длиннее 1 мс) */
    const uint32_t dt = DWT->CYCCNT - t0;
    if (dt > s_isr_max) s_isr_max = dt;
    if (__HAL_TIM_GET_FLAG(&htim2, TIM_FLAG_UPDATE) != RESET) s_overruns++;
}

uint8_t Ctrl_PopSample(CtrlSample_t *s)
{
    if (s_tail == s_head) return 0u;
    *s = s_ring[s_tail];
    __DMB();
    s_tail = (s_tail + 1u) & (RING_SIZE - 1u);
    return 1u;
}

void Ctrl_GetStats(uint32_t *isr_max_cycles, uint32_t *overruns, uint32_t *dropped)
{
    *isr_max_cycles = s_isr_max;
    *overruns       = s_overruns;
    *dropped        = s_dropped;
}
