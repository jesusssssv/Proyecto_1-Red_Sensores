/*
 * UART_Comm.h
 * 
 * Librería para comunicación UART con ESP32
 * Manejo de transmisión de datos de sensores
 */

// Configuración de baudrate
#ifndef UART_H
#define UART_H

#define  F_CPU 16000000

#include <stdio.h>
#include <string.h>
#include <avr/io.h>

void UART_Init(unsigned long baud);
void UART_Transmit(unsigned char data);
unsigned char UART_Receive(void);

#endif
