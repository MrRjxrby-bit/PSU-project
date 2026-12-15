/*
 * telemetry.c
 *
 *  Created on: Dec 12, 2026
 *      Author: vladimirryab
 */
#include "telemetry.h"
#include "ctrl.h"
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <stdio.h>

#define TX_BUF_SIZE  512u
#define LINE_MAX_LEN 160u        /* запас на самую длинную строку (заголовок) */

static uint8_t s_tx[TX_BUF_SIZE];   /* CDC_Transmit_FS хранит указатель, буфер не трогаем до конца передачи */

extern USBD_HandleTypeDef hUsbDeviceFS;

static uint8_t UsbTxReady(void)
{
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    return (hcdc != NULL) && (hcdc->TxState == 0U);
}

static uint8_t s_was_running;

void Telemetry_Poll(void)
{
    CtrlSample_t smp;
    const uint8_t running = Ctrl_IsRunning();   /* читаем ДО опустошения буфера */

    /* Хоста нет (кабель не подключён / не перечислились): выбрасываем накопленное */
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
        uint32_t discarded = 0u;
        while (Ctrl_PopSample(&smp)) { discarded++; }
        (void)discarded;
        s_was_running = 0u;
        return;
    }
    if (!UsbTxReady()) return;

    if (running != 0u) s_was_running = 1u;

    uint32_t len = 0u;
    uint8_t drained = 0u;
    while ((len + LINE_MAX_LEN) <= TX_BUF_SIZE) {
        if (!Ctrl_PopSample(&smp)) { drained = 1u; break; }
        char *dst = (char *)&s_tx[len];
        const uint32_t room = TX_BUF_SIZE - len;
        int n;

        if (smp.k == 0u) {
            uint32_t cyc, ovr, drp;
            Ctrl_GetStats(&cyc, &ovr, &drp);
            n = snprintf(dst, room,
                         "# isr_max=%lu cycles (%lu us), overruns=%lu, dropped=%lu\r\n"
                         "t_ms,ref,theta,eps,u (x1e-3)\r\n",
                         (unsigned long)cyc,
                         (unsigned long)(cyc / (SystemCoreClock / 1000000u)),
                         (unsigned long)ovr, (unsigned long)drp);
            if (n > 0) { len += ((uint32_t)n < room) ? (uint32_t)n : (room - 1u); }
            dst = (char *)&s_tx[len];
        }

        n = snprintf(dst, TX_BUF_SIZE - len, "%lu,%ld,%ld,%ld,%ld\r\n",
                     (unsigned long)smp.k, (long)smp.ref, (long)smp.theta,
                     (long)smp.eps, (long)smp.u);
        if (n > 0) { len += ((uint32_t)n < (TX_BUF_SIZE - len)) ? (uint32_t)n : (TX_BUF_SIZE - len - 1u); }
    }

    if (drained && (running == 0u) && (s_was_running != 0u)) {
        const int n = snprintf((char *)&s_tx[len], TX_BUF_SIZE - len, "# end\r\n");
        if (n > 0) len += (uint32_t)n;
        s_was_running = 0u;
    }

    if (len > 0u) {
        (void)CDC_Transmit_FS(s_tx, (uint16_t)len);
    }
}
