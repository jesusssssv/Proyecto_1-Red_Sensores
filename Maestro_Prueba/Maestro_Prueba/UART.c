#include "UART.h"


void UART_Init(unsigned long baud) {
	unsigned int ubrr = F_CPU / 16 / baud - 1;
	UBRR0H = (unsigned char)(ubrr >> 8);
	UBRR0L = (unsigned char)ubrr;
	UCSR0B = (1 << RXEN0) | (1 << TXEN0); // Habilitar RX y TX
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8 bits de datos, 1 bit de parada
}

void UART_Transmit(unsigned char data) {
	while (!(UCSR0A & (1 << UDRE0))); // Esperar a que el buffer esté vacío
	UDR0 = data; // Enviar dato
}

unsigned char UART_Receive(void) {
	while (!(UCSR0A & (1 << RXC0))); // Esperar a que se reciba un dato
	return UDR0; // Retornar dato recibido
}
