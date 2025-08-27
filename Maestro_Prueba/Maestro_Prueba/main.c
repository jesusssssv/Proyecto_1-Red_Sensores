/*
 * Maestro_I2C_UART_Completo_Bidireccional_Servo_Mejorado.c
 * 
 * CÓDIGO MAESTRO PARA 3 ESCLAVOS CON COMUNICACIÓN UART AL ESP32
 * MEJORADO: Sistema bidireccional con LED de estado y control de servomotor
 * - VL53L0X (sensor de distancia)
 * - TCS3200 (sensor de color) con SERVOMOTOR - Dirección 0x20
 * - Banda Transportadora HX711 (peso) - Dirección 0x30
 * - Envío de datos al ESP32 vía UART
 * - Recepción de comandos del ESP32 vía UART con LED indicador
 * - Control START/STOP de la banda transportadora vía I2C
 * - Control de SERVOMOTOR en el esclavo de color vía I2C
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>
#include <string.h>
#include "LCD_8bits.h"
#include "I2C_Global.h"
#include "VL53L0X_PB.h"
#include "UART.h"

// Configuración de UART
#define BAUD 9600

// Direcciones de esclavos I2C
#define SLAVE_TCS3200   0x20
#define SLAVE_BANDA     0x30

// Comandos para el esclavo TCS3200
#define CMD_PREP        'C'
#define CMD_GET_WEIGHT  'W'
#define CMD_GET_STATE   'S'

// Comandos para el esclavo de la banda transportadora
#define CMD_START       'T'         // Comando para iniciar proceso
#define CMD_STOP        'P'         // Comando para parar proceso
#define CMD_EMERGENCY   'E'         // Comando de emergencia

// NUEVO: Comandos para control de servomotor en esclavo TCS3200
#define CMD_SERVO_ANGLE 'A'         // Comando para establecer ángulo del servo

// Protocolo UART para ESP32 - ENVÍO DE DATOS
#define UART_START_BYTE    0xAA
#define UART_END_BYTE      0x55
#define UART_CMD_DISTANCE  'D'
#define UART_CMD_WEIGHT    'W'
#define UART_CMD_COLOR     'C'
#define UART_CMD_STATUS    'S'

// Protocolo UART para ESP32 - RECEPCIÓN DE COMANDOS
#define UART_CMD_FROM_ESP32_START     0xBB
#define UART_CMD_FROM_ESP32_END       0x66
#define UART_CMD_START_BUTTON         'S'  // Comando para botón start
#define UART_CMD_SERVO_CONTROL        'V'  // NUEVO: Comando para control de servo

// Estados para máquina de estados no bloqueante
typedef enum {
    STATE_READ_DISTANCE,
    STATE_PREP_COLOR,
    STATE_READ_COLOR,
    STATE_READ_WEIGHT,
    STATE_UPDATE_DISPLAY,
    STATE_SEND_UART,
    STATE_DELAY
} system_state_t;

// Estados para recepción UART del ESP32
typedef enum {
    UART_RX_WAIT_START,
    UART_RX_READ_COMMAND,
    UART_RX_READ_DATA,
    UART_RX_WAIT_END
} uart_rx_state_t;

// Variables globales
uint8_t color_code = 0;
uint16_t distance = 0;
float current_weight = 0.0f;
uint8_t banda_state = 0;
char buffer[20];

// Contadores de error para cada dispositivo
uint8_t vl53_error_count = 0;
uint8_t tcs_error_count = 0;
uint8_t banda_error_count = 0;

// Variables de control de timing
system_state_t current_state = STATE_READ_DISTANCE;
uint16_t state_timer = 0;
uint8_t cycle_counter = 0;
uint8_t uart_send_counter = 0;

// Banderas de estado
uint8_t vl53_available = 1;
uint8_t tcs_available = 1;
uint8_t banda_available = 1;
uint8_t color_prep_sent = 0;

// Variables para recepción de comandos del ESP32
uart_rx_state_t uart_rx_state = UART_RX_WAIT_START;
uint8_t start_button_state = 0;  // 0 = OFF, 1 = ON
uint8_t led_status_pin = 0;      // Pin A0 para LED de estado

// NUEVO: Variables para control de servomotor
uint8_t servo_angle = 90;        // Ángulo actual del servo (0-180)
uint8_t servo_command = 0;       // Comando recibido del ESP32

// Variable para rastrear el estado anterior del botón y servo
uint8_t previous_start_button_state = 0xFF;  // Valor inicial diferente
uint8_t previous_servo_angle = 0xFF;         // NUEVO: Estado anterior del servo

// Variables para debug UART
volatile uint16_t debug_rx_count = 0;
volatile uint16_t debug_valid_commands = 0;

// Función para inicializar pin A0 como salida para LED de estado
void Init_Status_LED(void) {
    DDRC |= (1 << DDC0);      // Configurar A0 (PC0) como salida
    PORTC &= ~(1 << PORTC0);  // Inicializar LED apagado
}

// Función para controlar LED de estado en A0
void Set_Status_LED(uint8_t state) {
    if (state) {
        PORTC |= (1 << PORTC0);   // Encender LED en A0
    } else {
        PORTC &= ~(1 << PORTC0);  // Apagar LED en A0
    }
}

// Función para verificar si hay datos disponibles en UART
uint8_t UART_Available(void) {
    return (UCSR0A & (1 << RXC0)) ? 1 : 0;
}

// Función para leer UART sin bloquear
uint8_t UART_Read_NonBlocking(uint8_t *data) {
    if (UCSR0A & (1 << RXC0)) {
        *data = UDR0;
        return 1;  // Éxito
    }
    return 0;  // No hay datos disponibles
}

// Función para enviar comando START/STOP al esclavo de la banda
uint8_t Send_Start_Stop_Command_To_Banda(uint8_t start_state) {
    uint8_t status;
    uint8_t command;
    
    if (!banda_available) return 0;
    
    // Determinar el comando según el estado del botón
    command = start_state ? CMD_START : CMD_STOP;
    
    // Iniciar comunicación I2C con el esclavo de la banda
    status = I2C_Start((SLAVE_BANDA << 1) | 0);  // Modo escritura
    if (status != I2C_SLA_W_ACK) {
        I2C_Stop();
        banda_error_count++;
        return 0;
    }
    
    // Enviar comando
    status = I2C_Write(command);
    if (status != I2C_DATA_W_ACK) {
        I2C_Stop();
        banda_error_count++;
        return 0;
    }
    
    I2C_Stop();
    
    // Pequeña pausa para que el esclavo procese el comando
    _delay_ms(10);
    
    return 1;  // Éxito
}

// NUEVO: Función para enviar comando de ángulo de servo al esclavo TCS3200
uint8_t Send_Servo_Angle_To_TCS3200(uint8_t angle) {
    uint8_t status;
    
    if (!tcs_available) return 0;
    
    // Validar rango del servo (0-180)
    if (angle > 180) angle = 180;
    
    // Iniciar comunicación I2C con el esclavo TCS3200
    status = I2C_Start((SLAVE_TCS3200 << 1) | 0);  // Modo escritura
    if (status != I2C_SLA_W_ACK) {
        I2C_Stop();
        tcs_error_count++;
        return 0;
    }
    
    // Enviar comando de servo
    status = I2C_Write(CMD_SERVO_ANGLE);
    if (status != I2C_DATA_W_ACK) {
        I2C_Stop();
        tcs_error_count++;
        return 0;
    }
    
    // Enviar ángulo del servo
    status = I2C_Write(angle);
    if (status != I2C_DATA_W_ACK) {
        I2C_Stop();
        tcs_error_count++;
        return 0;
    }
    
    I2C_Stop();
    
    // Pequeña pausa para que el esclavo procese el comando
    _delay_ms(10);
    
    return 1;  // Éxito
}

// Función para verificar si el estado del botón ha cambiado y enviar comando
void Check_And_Send_Start_Command(void) {
    // Solo enviar comando si el estado ha cambiado
    if (start_button_state != previous_start_button_state) {
        if (Send_Start_Stop_Command_To_Banda(start_button_state)) {
            // Comando enviado exitosamente
            previous_start_button_state = start_button_state;
            banda_error_count = 0;  // Resetear contador de errores
            
            // Flash LED para indicar comando enviado
            Set_Status_LED(1);
            _delay_ms(100);
            if (!start_button_state) {
                Set_Status_LED(0);
            }
        } else {
            // Error al enviar comando - incrementar contador de errores
            if (banda_error_count > 5) {
                banda_available = 0;  // Marcar como no disponible si hay muchos errores
            }
        }
    }
}

// NUEVO: Función para verificar si el ángulo del servo ha cambiado y enviar comando
void Check_And_Send_Servo_Command(void) {
    // Solo enviar comando si el ángulo ha cambiado
    if (servo_angle != previous_servo_angle) {
        if (Send_Servo_Angle_To_TCS3200(servo_angle)) {
            // Comando enviado exitosamente
            previous_servo_angle = servo_angle;
            tcs_error_count = 0;  // Resetear contador de errores
            
            // Double flash LED para indicar comando de servo enviado
            Set_Status_LED(1);
            _delay_ms(50);
            Set_Status_LED(0);
            _delay_ms(50);
            Set_Status_LED(1);
            _delay_ms(50);
            if (!start_button_state) {
                Set_Status_LED(0);
            }
        } else {
            // Error al enviar comando - incrementar contador de errores
            if (tcs_error_count > 5) {
                tcs_available = 0;  // Marcar como no disponible si hay muchos errores
            }
        }
    }
}

// MEJORADO: Función para procesar comandos del ESP32
void Process_ESP32_Commands(void) {
    uint8_t received_byte;
    static uint8_t current_command = 0;
    
    // Procesar todos los bytes disponibles
    while (UART_Available()) {
        if (UART_Read_NonBlocking(&received_byte)) {
            debug_rx_count++; // Contador de debug
            
            switch (uart_rx_state) {
                case UART_RX_WAIT_START:
                    if (received_byte == UART_CMD_FROM_ESP32_START) {
                        uart_rx_state = UART_RX_READ_COMMAND;
                    }
                    break;
                    
                case UART_RX_READ_COMMAND:
                    current_command = received_byte;
                    if (received_byte == UART_CMD_START_BUTTON || received_byte == UART_CMD_SERVO_CONTROL) {
                        // Comando reconocido, proceder a leer datos
                        uart_rx_state = UART_RX_READ_DATA;
                    } else {
                        // Comando no reconocido, volver al inicio
                        uart_rx_state = UART_RX_WAIT_START;
                    }
                    break;
                    
                case UART_RX_READ_DATA:
                    // NUEVO: Procesar datos según el tipo de comando
                    if (current_command == UART_CMD_START_BUTTON) {
                        // Comando de botón start
                        start_button_state = received_byte; // 0 = OFF, 1 = ON
                    } else if (current_command == UART_CMD_SERVO_CONTROL) {
                        // NUEVO: Comando de servo
                        servo_angle = received_byte; // 0-180 grados
                        if (servo_angle > 180) servo_angle = 180; // Validar rango
                    }
                    uart_rx_state = UART_RX_WAIT_END;
                    break;
                    
                case UART_RX_WAIT_END:
                    if (received_byte == UART_CMD_FROM_ESP32_END) {
                        // COMANDO COMPLETO - Actualizar LED según el estado del botón
                        Set_Status_LED(start_button_state);
                        debug_valid_commands++; // Incrementar contador de comandos válidos
                        
                        // Flash rápido del LED para confirmar recepción
                        if (current_command == UART_CMD_START_BUTTON && start_button_state == 0) {
                            // Si el comando es apagar, hacer un flash antes de apagar
                            Set_Status_LED(1);
                            _delay_ms(50);
                            Set_Status_LED(0);
                        } else if (current_command == UART_CMD_SERVO_CONTROL) {
                            // Triple flash para comando de servo
                            for (uint8_t i = 0; i < 3; i++) {
                                Set_Status_LED(1);
                                _delay_ms(30);
                                Set_Status_LED(0);
                                _delay_ms(30);
                            }
                            if (start_button_state) {
                                Set_Status_LED(1);
                            }
                        }
                    }
                    uart_rx_state = UART_RX_WAIT_START;
                    break;
                    
                default:
                    uart_rx_state = UART_RX_WAIT_START;
                    break;
            }
        }
    }
}

// Función para enviar datos al ESP32 vía UART
void Send_Data_To_ESP32(void) {
    // Debug - indicar que se está enviando
    static uint16_t send_counter = 0;
    send_counter++;
    
    // Enviar byte de inicio
    UART_Transmit(UART_START_BYTE);
    _delay_ms(5); // Pausa entre bytes
    
    // Enviar distancia
    UART_Transmit(UART_CMD_DISTANCE);
    _delay_ms(5);
    UART_Transmit((distance >> 8) & 0xFF);  // Byte alto
    _delay_ms(5);
    UART_Transmit(distance & 0xFF);         // Byte bajo
    _delay_ms(5);
    
    // Enviar peso (convertir float a int y enviar como 2 bytes)
    uint16_t weight_int = (uint16_t)(current_weight * 10); // Multiplicar por 10 para conservar un decimal
    UART_Transmit(UART_CMD_WEIGHT);
    _delay_ms(5);
    UART_Transmit((weight_int >> 8) & 0xFF);  // Byte alto
    _delay_ms(5);
    UART_Transmit(weight_int & 0xFF);         // Byte bajo
    _delay_ms(5);
    
    // Enviar color
    UART_Transmit(UART_CMD_COLOR);
    _delay_ms(5);
    UART_Transmit(color_code);
    _delay_ms(5);
    
    // Enviar estados de dispositivos (opcional para diagnóstico)
    UART_Transmit(UART_CMD_STATUS);
    _delay_ms(5);
    uint8_t status_byte = 0;
    if (vl53_available) status_byte |= 0x01;
    if (tcs_available) status_byte |= 0x02;
    if (banda_available) status_byte |= 0x04;
    // Agregar estado del botón start al status
    if (start_button_state) status_byte |= 0x08;
    UART_Transmit(status_byte);
    _delay_ms(5);
    
    // Enviar byte de fin
    UART_Transmit(UART_END_BYTE);
    _delay_ms(10); // Pausa final
    
    // Flash LED para indicar envío (si el botón start está apagado)
    if (!start_button_state) {
        Set_Status_LED(1);
        _delay_ms(100);
        Set_Status_LED(0);
    }
}

// Función mejorada para recuperación de errores I2C
void I2C_Recovery(void) {
    DDRC |= (1 << DDC5);
    
    for (uint8_t i = 0; i < 9; i++) {
        PORTC |= (1 << DDC5);
        _delay_us(10);
        PORTC &= ~(1 << DDC5);
        _delay_us(10);
    }
    
    DDRC &= ~(1 << DDC5);
    _delay_ms(10);
    
    I2C_Init(100000);
}

// Función no bloqueante para leer VL53L0X
uint8_t Read_VL53L0X_NonBlocking(void) {
    static uint8_t vl53_step = 0;
    static uint16_t vl53_timer = 0;
    
    switch(vl53_step) {
        case 0:
            if (vl53_available) {
                VL53L0X_StartMeasurement();
                vl53_step = 1;
                vl53_timer = 0;
            }
            return 0;
            
        case 1:
            vl53_timer++;
            if (vl53_timer >= 50) {
                uint16_t new_distance = VL53L0X_ReadDistance();
                
                if (new_distance != 0xFFFF && VL53L0X_GetLastError() == VL53L0X_ERROR_NONE) {
                    distance = new_distance;
                    vl53_error_count = 0;
                } else {
                    vl53_error_count++;
                    if (vl53_error_count > 10) {
                        distance = 0;
                        if (vl53_error_count > 20) {
                            vl53_available = 0;
                        }
                    }
                }
                
                vl53_step = 0;
                return 1;
            }
            return 0;
    }
    
    return 1;
}

// Función no bloqueante para preparar TCS3200
uint8_t Prep_TCS3200_NonBlocking(void) {
    uint8_t status;
    
    if (!tcs_available) return 1;
    
    status = I2C_Start((SLAVE_TCS3200 << 1) | 0);
    if (status != I2C_SLA_W_ACK) {
        I2C_Stop();
        tcs_error_count++;
        return 1;
    }
    
    status = I2C_Write(CMD_PREP);
    if (status != I2C_DATA_W_ACK) {
        I2C_Stop();
        tcs_error_count++;
        return 1;
    }
    
    I2C_Stop();
    return 1;
}

// Función no bloqueante para leer color del TCS3200
uint8_t Read_TCS3200_NonBlocking(void) {
    uint8_t status;
    uint8_t color_data;
    
    if (!tcs_available) return 1;
    
    status = I2C_Start((SLAVE_TCS3200 << 1) | 1);
    if (status != I2C_SLA_R_ACK) {
        I2C_Stop();
        tcs_error_count++;
        return 1;
    }
    
    color_data = I2C_ReadNACK();
    I2C_Stop();
    
    if (color_data != 0xFF) {
        color_code = color_data;
        tcs_error_count = 0;
    } else {
        tcs_error_count++;
    }
    
    if (tcs_error_count > 10) {
        color_code = 0xFF;
        if (tcs_error_count > 20) {
            tcs_available = 0;
        }
    }
    
    return 1;
}

// Función no bloqueante para leer peso de la banda
uint8_t Read_Banda_NonBlocking(void) {
    uint8_t status;
    uint8_t weight_bytes[4];
    
    if (!banda_available) return 1;
    
    union {
        float f;
        uint8_t bytes[4];
    } weight_union;
    
    status = I2C_Start((SLAVE_BANDA << 1) | 0);
    if (status != I2C_SLA_W_ACK) {
        I2C_Stop();
        banda_error_count++;
        return 1;
    }
    
    status = I2C_Write(CMD_GET_WEIGHT);
    if (status != I2C_DATA_W_ACK) {
        I2C_Stop();
        banda_error_count++;
        return 1;
    }
    
    I2C_Stop();
    _delay_ms(5);
    
    if (I2C_ReadMultiple(SLAVE_BANDA, CMD_GET_WEIGHT, weight_bytes, 4) == 4) {
        for (uint8_t i = 0; i < 4; i++) {
            weight_union.bytes[i] = weight_bytes[i];
        }
        current_weight = weight_union.f;
        banda_error_count = 0;
    } else {
        banda_error_count++;
        if (banda_error_count > 10) {
            current_weight = -1.0f;
            if (banda_error_count > 20) {
                banda_available = 0;
            }
        }
    }
    
    return 1;
}

// MEJORADO: Función para actualizar display LCD incluyendo info del servo
void Update_LCD_Display(void) {
    LCD8_Set_Cursor(0, 0);
    LCD8_Write_String("Nvl:  Wgt:     ");
    
    LCD8_Set_Cursor(0, 1);
    
    if (distance < 2000 && distance > 0 && vl53_available) {
        sprintf(buffer, "%umm", distance);
        LCD8_Write_String(buffer);
        uint8_t len = strlen(buffer);
        for (uint8_t i = len; i < 8; i++) {
            LCD8_Write_Char(' ');
        }
    } else {
        LCD8_Write_String("---     ");
    }
    
    LCD8_Set_Cursor(7, 1);
    if (current_weight >= 0 && current_weight < 999 && banda_available) {
        sprintf(buffer, "%dg", (int)current_weight);
        LCD8_Write_String(buffer);
        uint8_t len = strlen(buffer);
        for (uint8_t i = len; i < 8; i++) {
            LCD8_Write_Char(' ');
        }
    } else {
        LCD8_Write_String("---     ");
    }
    
    LCD8_Set_Cursor(12, 0);
    LCD8_Write_String("Clr:");
    
    LCD8_Set_Cursor(12, 1);
    if (tcs_available) {
        switch(color_code) {
            case 0: LCD8_Write_String("NON"); break;
            case 1: LCD8_Write_String("RED"); break;
            case 2: LCD8_Write_String("GRN"); break;
            case 3: LCD8_Write_String("BLU"); break;
            default: LCD8_Write_String("ERR"); break;
        }
    } else {
        LCD8_Write_String("---");
    }
    
    /*// NUEVO: Mostrar información del servo en una segunda línea temporal cada 10 ciclos
    static uint8_t servo_display_counter = 0;
    servo_display_counter++;
    
    if (servo_display_counter >= 10) {
        servo_display_counter = 0;
        
        // Mostrar info del servo por 1 segundo
        LCD8_Set_Cursor(0, 0);
        LCD8_Write_String("Servo: ");
        sprintf(buffer, "%d", servo_angle);
        LCD8_Write_String(buffer);
        LCD8_Write_String("°      ");
        
        _delay_ms(1000); // Mostrar por 1 segundo
    }*/
}

// Función para recuperación periódica de dispositivos
void Recover_Devices(void) {
    static uint8_t recovery_counter = 0;
    
    recovery_counter++;
    
    if (recovery_counter >= 100) {
        recovery_counter = 0;
        
        if (!vl53_available) {
            if (VL53L0X_Init()) {
                vl53_available = 1;
                vl53_error_count = 0;
            }
        }
        
        if (!tcs_available) {
            tcs_available = 1;
            tcs_error_count = 0;
        }
        
        if (!banda_available) {
            banda_available = 1;
            banda_error_count = 0;
        }
        
        if (vl53_error_count > 15 || tcs_error_count > 15 || banda_error_count > 15) {
            I2C_Recovery();
        }
    }
}

int main(void) {
    // Inicialización de periféricos
    initLCD8();
    UART_Init(BAUD);
    Init_Status_LED(); // Inicializar LED de estado en A0
    
    LCD8_Clear();
    LCD8_Set_Cursor(0, 0);
    LCD8_Write_String("Sis. Industrial");
    LCD8_Set_Cursor(0, 1);
    LCD8_Write_String("Iniciando...");
    _delay_ms(2000);


    I2C_Init(100000);
    
    LCD8_Clear();
    LCD8_Set_Cursor(0, 0);
    LCD8_Write_String("Init VL53L0X...");
    
    if (VL53L0X_Init()) {
        LCD8_Set_Cursor(0, 1);
        LCD8_Write_String("VL53L0X OK!");
        vl53_available = 1;
    } else {
        LCD8_Set_Cursor(0, 1);
        LCD8_Write_String("VL53L0X ERROR!");
        vl53_available = 0;
    }
    
    _delay_ms(1500);
    LCD8_Clear();
    
    // Flash LED 3 veces para indicar que el sistema está listo
    for (uint8_t i = 0; i < 3; i++) {
        Set_Status_LED(1);
        _delay_ms(200);
        Set_Status_LED(0);
        _delay_ms(200);
    }
    
    current_state = STATE_READ_DISTANCE;
    state_timer = 0;
    uart_rx_state = UART_RX_WAIT_START;
    
    // Loop principal - MÁQUINA DE ESTADOS NO BLOQUEANTE
    while (1) {
        // CRÍTICO: Procesar comandos UART SIEMPRE, fuera de la máquina de estados
        Process_ESP32_Commands();
        
        // Verificar y enviar comandos de START/STOP al esclavo de la banda
        Check_And_Send_Start_Command();
        
        // NUEVO: Verificar y enviar comandos de SERVO al esclavo TCS3200
        Check_And_Send_Servo_Command();
        
        switch(current_state) {
            case STATE_READ_DISTANCE:
                if (Read_VL53L0X_NonBlocking()) {
                    current_state = STATE_PREP_COLOR;
                    state_timer = 0;
                }
                break;
                
            case STATE_PREP_COLOR:
                if (cycle_counter % 2 == 0) {
                    Prep_TCS3200_NonBlocking();
                    color_prep_sent = 1;
                    current_state = STATE_READ_COLOR;
                    state_timer = 0;
                } else {
                    current_state = STATE_READ_WEIGHT;
                }
                break;
                
            case STATE_READ_COLOR:
                state_timer++;
                if (state_timer >= 10) {
                    Read_TCS3200_NonBlocking();
                    current_state = STATE_READ_WEIGHT;
                    state_timer = 0; 
                }
                break;
                
            case STATE_READ_WEIGHT:
                if (cycle_counter % 3 == 0) {
                    Read_Banda_NonBlocking();
                }
                current_state = STATE_UPDATE_DISPLAY;
                break;
                
            case STATE_UPDATE_DISPLAY:
                Update_LCD_Display();
                current_state = STATE_SEND_UART;
                break;
                
            case STATE_SEND_UART:
                // Enviar datos al ESP32 cada 5 ciclos (~1 segundo) para mejorar comunicación
                uart_send_counter++;
                if (uart_send_counter >= 5) {
                    Send_Data_To_ESP32();
                    uart_send_counter = 0;
                }
                current_state = STATE_DELAY;
                state_timer = 0;
                break;
                
            case STATE_DELAY:
                state_timer++;
                if (state_timer >= 20) {
                    current_state = STATE_READ_DISTANCE;
                    state_timer = 0;
                    
                    cycle_counter++;
                    if (cycle_counter >= 12) cycle_counter = 0;
                    
                    Recover_Devices();
                }
                break;
        }
        
        _delay_ms(10);
    }
    
    return 0;
}