#ifndef __KEY_H
#define __KEY_H

#include "main.h"

/* Initialize the encoder button, K3, and the TIM4 rotary encoder. */
void Key_Init(void);

/* Scan the buttons and rotary encoder and handle pending task settings. */
void Key_Scan(void);

/* Draw task settings plus the latest ball deviation and velocity. */
void Key_ShowUI(void);

#endif /* __KEY_H */
