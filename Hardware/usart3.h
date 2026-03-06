#ifndef _USART_H
#define _USART_H
#include "sys.h"

void USART3_IRQHandler(void);
void uart3_init(u32 bound);
void Usart3_SendData(char data)
void Usart3_SendString(char* String);
#endif
