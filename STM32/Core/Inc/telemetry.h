/*
 * telemetry.h
 *
 *  Created on: Dec 12, 2026
 *      Author: vladimirryab
 */

#ifndef TELEMETRY_H
#define TELEMETRY_H

/* Вызывать из while(1): достаёт отсчёты из буфера и отправляет их по USB CDC */
void Telemetry_Poll(void);

#endif
