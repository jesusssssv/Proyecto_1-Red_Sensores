/*
 * Esclavo_TCS3200_Con_Control_Servo_Completo.c
 *
 * MEJORADO PARA CONTROL COMPLETO DE SERVOMOTOR VIA I2C
 * - Protocolo I2C optimizado con maestro
 * - Control de servo mediante comando 'A' + ángulo (0-180°)
 * - Detección de color automática con control de servo por color azul
 * - Control manual de servo desde Adafruit via maestro
 * - Debugging mejorado via UART
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <string.h>
#include "uart.h"
#include "TCS3200.h"
#include "I2C_Global.h"
#include "servo.h"

#define SLAVE_ADDRESS 0x20

// Comandos I2C del maestro
#define CMD_PREP        'C'     // Comando para preparar lectura de color
#define CMD_SERVO_ANGLE 'A'     // NUEVO: Comando para controlar ángulo del servo

// Variables globales
volatile uint8_t color_code = 0;        // 0=NONE, 1=RED, 2=GREEN, 3=BLUE
volatile uint8_t command_received = 0;
volatile uint8_t servo_angle_received = 0;
volatile uint8_t i2c_data_ready = 0;
volatile uint8_t update_requested = 0;
volatile uint8_t servo_command_pending = 0;  // NUEVO: Bandera para comando de servo pendiente

// Variables de control del servo
volatile uint8_t current_servo_angle = 90;
volatile uint8_t target_servo_angle = 90;
volatile uint8_t servo_moved_by_color = 0;   // Bandera para saber si servo fue movido por detección de color
volatile uint8_t servo_manual_control = 0;   // NUEVO: Bandera para control manual desde Adafruit

// Estados del sistema
typedef enum {
    I2C_STATE_IDLE,
    I2C_STATE_WAIT_SERVO_ANGLE,
    I2C_STATE_PROCESSING
} i2c_state_t;

volatile i2c_state_t i2c_state = I2C_STATE_IDLE;

char color_string[10];
uint8_t i2c_error_count = 0;
uint16_t servo_commands_received = 0;  // Contador de comandos de servo recibidos

// Función para convertir color detectado a código estándar
uint8_t convert_color_to_code(const char* color_detected) {
    if (strcmp(color_detected, "ROJO") == 0) {
        return 1;  // RED
    }
    else if (strcmp(color_detected, "VERDE") == 0) {
        return 2;  // GREEN  
    }
    else if (strcmp(color_detected, "AZUL") == 0) {
        return 3;  // BLUE
    }
    else {
        return 0;  // NONE/UNKNOWN
    }
}

// NUEVO: Función para mover servo a ángulo específico
void set_servo_angle(uint8_t angle) {
    // Validar rango del servo (0-180)
    if (angle > 180) angle = 180;
    
    // Actualizar ángulo actual
    current_servo_angle = angle;
    
    // Mover servo físicamente
    servo_set_angle(angle);
    
    // Debug por UART
    uart_string("Servo -> ");
    uart_print_number(angle);
    uart_string("°\n");
}

// Control de servo: por color automático vs manual desde Adafruit
void control_servo_by_color(uint8_t code) {
    static uint8_t previous_color = 0;
    
    // Si hay control manual activo, no procesar control automático por color
    if (servo_manual_control) {
        if (code != previous_color) {
            previous_color = code;
            uart_string("Control manual activo - Color ignorado: ");
            switch(code) {
                case 1: uart_string("ROJO\n"); break;
                case 2: uart_string("VERDE\n"); break;
                case 3: uart_string("AZUL\n"); break;
                default: uart_string("NINGUNO\n"); break;
            }
        }
        return;
    }
    
    // Control automático por color (solo si no hay control manual)
    if (code != previous_color) {
        previous_color = code;
        
        switch(code) {
            case 3: // BLUE - El servo se mueve automáticamente para azul
                if (!servo_moved_by_color) {
                    set_servo_angle(180);
                    servo_moved_by_color = 1;
                    uart_string("AZUL detectado - Servo automático -> 180°\n");
                }
                break;
                
            case 1: // RED - Solo reportar
                uart_string("ROJO detectado\n");
                // Regresar servo si estaba en posición de color azul
                if (servo_moved_by_color) {
                    set_servo_angle(90);
                    servo_moved_by_color = 0;
                    uart_string("Servo regresó -> 90°\n");
                }
                break;
                
            case 2: // GREEN - Solo reportar
                uart_string("VERDE detectado\n");
                // Regresar servo si estaba en posición de color azul
                if (servo_moved_by_color) {
                    set_servo_angle(90);
                    servo_moved_by_color = 0;
                    uart_string("Servo regresó -> 90°\n");
                }
                break;
                
            default: // NONE - Regresar servo si estaba movido por color
                if (servo_moved_by_color) {
                    set_servo_angle(90);
                    servo_moved_by_color = 0;
                    uart_string("Sin color - Servo regresó -> 90°\n");
                }
                break;
        }
    }
}

// MEJORADO: ISR I2C con soporte para comando de servo
ISR(TWI_vect) {
    uint8_t status = TWI_SR & 0xF8;

    switch(status) {
        // === MODO ESCLAVO RECEPTOR ===
        case 0x60: // SLA+W recibido, ACK enviado
            command_received = 0;
            servo_angle_received = 0;
            i2c_state = I2C_STATE_IDLE;
            TWI_CR = (1<<TWEN) | (1<<TWINT) | (1<<TWEA) | (1<<TWIE);
            break;

        case 0x80: // Dato recibido, ACK enviado
            switch(i2c_state) {
                case I2C_STATE_IDLE:
                    command_received = TWI_DR;
                    
                    if (command_received == 'C') {
                        // Comando de preparación para lectura de color
                        update_requested = 1;
                        i2c_data_ready = 1;
                        uart_string("CMD 'C' recibido\n");
                        
                    } else if (command_received == CMD_SERVO_ANGLE) {
                        // NUEVO: Comando para controlar servo
                        i2c_state = I2C_STATE_WAIT_SERVO_ANGLE;
                        uart_string("CMD 'A' recibido - Esperando ángulo\n");
                        
                    } else {
                        uart_string("Comando desconocido: ");
                        uart_print_number(command_received);
                        uart_string("\n");
                    }
                    break;
                    
                case I2C_STATE_WAIT_SERVO_ANGLE:
                    // Recibir ángulo del servo
                    servo_angle_received = TWI_DR;
                    servo_command_pending = 1;
                    i2c_state = I2C_STATE_PROCESSING;
                    
                    servo_commands_received++;  // Incrementar contador
                    
                    uart_string("Ángulo recibido: ");
                    uart_print_number(servo_angle_received);
                    uart_string("° (Comando #");
                    uart_print_number(servo_commands_received);
                    uart_string(")\n");
                    break;
                    
                default:
                    i2c_state = I2C_STATE_IDLE;
                    break;
            }
            
            TWI_CR = (1<<TWEN) | (1<<TWINT) | (1<<TWEA) | (1<<TWIE);
            break;

        case 0xA0: // STOP o START repetido recibido
            i2c_state = I2C_STATE_IDLE;
            TWI_CR = (1<<TWEN) | (1<<TWINT) | (1<<TWEA) | (1<<TWIE);
            break;

        // === MODO ESCLAVO TRANSMISOR ===
        case 0xA8: // SLA+R recibido, ACK enviado
            // Enviar el código de color actual
            TWI_DR = color_code;
            TWI_CR = (1<<TWEN) | (1<<TWINT) | (1<<TWEA) | (1<<TWIE);
            
            uart_string("Enviando color: ");
            uart_print_number(color_code);
            uart_string("\n");
            break;

        case 0xB8: // Dato transmitido, ACK recibido
            TWI_CR = (1<<TWEN) | (1<<TWINT) | (1<<TWEA) | (1<<TWIE);
            break;

        case 0xC0: // Dato transmitido, NACK recibido
        case 0xC8: // Último dato transmitido, ACK recibido
            TWI_CR = (1<<TWEN) | (1<<TWINT) | (1<<TWEA) | (1<<TWIE);
            break;

        // === MANEJO DE ERRORES ===
        default:
            // Error: resetear y reinicializar
            i2c_state = I2C_STATE_IDLE;
            TWI_CR = (1<<TWEN) | (1<<TWINT) | (1<<TWEA) | (1<<TWIE);
            i2c_error_count++;
            uart_string("I2C ERROR: ");
            uart_print_number(status);
            uart_string("\n");
            break;
    }
}

// NUEVO: Función para procesar comando de servo pendiente
void process_servo_command(void) {
    if (servo_command_pending) {
        cli();  // Deshabilitar interrupciones
        servo_command_pending = 0;
        uint8_t angle_to_set = servo_angle_received;
        sei();  // Reactivar interrupciones
        
        // Activar control manual y desactivar control automático por color
        servo_manual_control = 1;
        servo_moved_by_color = 0;  // Resetear bandera de control por color
        
        // Establecer el nuevo ángulo
        set_servo_angle(angle_to_set);
        target_servo_angle = angle_to_set;
        
        uart_string("SERVO MANUAL activado - Ángulo: ");
        uart_print_number(angle_to_set);
        uart_string("°\n");
        
        // Si el ángulo es 90°, volver al modo automático después de un tiempo
        if (angle_to_set == 90) {
            uart_string("Regresando a modo automático en 3 segundos...\n");
            _delay_ms(3000);
            servo_manual_control = 0;
            uart_string("Modo automático reactivado\n");
        }
    }
}

// Función para actualizar color de forma segura
void update_color_detection(void) {
    // Deshabilitar interrupciones temporalmente para lectura segura
    cli();
    
    // Leer color del sensor
    tcs_get_color(color_string);
    
    // Convertir a código estándar
    uint8_t new_color_code = convert_color_to_code(color_string);
    
    // Actualizar código de color para I2C
    color_code = new_color_code;
    
    // Reactivar interrupciones
    sei();
    
    // Controlar servo según nuevo color (solo si no hay control manual)
    control_servo_by_color(color_code);
    
    // Debug por UART cada 10 lecturas para no saturar
    static uint8_t debug_counter = 0;
    debug_counter++;
    if (debug_counter >= 10) {
        debug_counter = 0;
        uart_string("Color: ");
        uart_string(color_string);
        uart_string(" -> ");
        uart_print_number(color_code);
        if (servo_manual_control) {
            uart_string(" [MANUAL]");
        }
        uart_string("\n");
    }
}

int main(void) {
    // Inicialización de periféricos
    uart_init();
    uart_string("\n=== TCS3200 + Servo Control Completo I2C ===\n");
    uart_string("Inicializando sistema mejorado...\n");
    
    // Inicializar TCS3200
    tcs_init();
    uart_string("TCS3200 inicializado OK\n");
    
    // Inicializar I2C como esclavo
    I2C_Slave_Init(SLAVE_ADDRESS);
    uart_string("I2C Esclavo en dirección 0x20 OK\n");
    
    // Inicializar servo
    servo_init();
    set_servo_angle(90);  // Posición inicial
    current_servo_angle = 90;
    target_servo_angle = 90;
    servo_moved_by_color = 0;
    servo_manual_control = 0;
    uart_string("Servo inicializado en posición 90° OK\n");
    
    // Habilitar interrupciones globales
    sei();
    
    uart_string("=== SISTEMA LISTO ===\n");
    uart_string("Funciones disponibles:\n");
    uart_string("- Detección automática de color\n");
    uart_string("- Servo automático con color AZUL -> 180°\n");
    uart_string("- Control manual de servo via I2C (comando 'A' + ángulo)\n");
    uart_string("- Comunicación I2C optimizada con maestro\n\n");
    
    // Calibración inicial del sensor
    uart_string("Calibrando sensor TCS3200...\n");
    _delay_ms(1000);
    tcs_calibrate();
    uart_string("Calibración completa!\n\n");
    
    // Lectura inicial
    update_color_detection();
    
    uint16_t main_loop_counter = 0;
    uint8_t system_status_counter = 0;
    
    // Loop principal mejorado
    while (1) {
        // PRIORIDAD MÁXIMA: Procesar comando de servo pendiente
        process_servo_command();
        
        // PRIORIDAD ALTA: Procesar comando de color del maestro
        if (update_requested) {
            cli();  // Deshabilitar interrupciones
            update_requested = 0;
            sei();  // Reactivar interrupciones
            
            uart_string("Procesando solicitud de color del maestro...\n");
            
            // Actualizar detección inmediatamente
            update_color_detection();
            
            // Pausa corta para estabilizar
            _delay_ms(5);
        }
        
        // PRIORIDAD NORMAL: Lectura periódica de color
        else {
            update_color_detection();
        }
        
        // Debug de estado del sistema cada 30 ciclos (aproximadamente cada 3 segundos)
        system_status_counter++;
        if (system_status_counter >= 30) {
            system_status_counter = 0;
            uart_string("\n--- ESTADO DEL SISTEMA ---\n");
            uart_string("Color actual: ");
            uart_print_number(color_code);
            uart_string(" (");
            uart_string(color_string);
            uart_string(")\n");
            uart_string("Servo: ");
            uart_print_number(current_servo_angle);
            uart_string("° - Modo: ");
            if (servo_manual_control) {
                uart_string("MANUAL");
            } else {
                uart_string("AUTOMÁTICO");
            }
            uart_string("\n");
            uart_string("Comandos de servo recibidos: ");
            uart_print_number(servo_commands_received);
            uart_string("\n");
            uart_string("Errores I2C: ");
            uart_print_number(i2c_error_count);
            uart_string("\n");
            uart_string("-------------------------\n\n");
        }
        
        // Conteo general de loops
        main_loop_counter++;
        
        // Pausa del loop principal
        _delay_ms(100);  // 100ms por ciclo = 10 Hz
    }
    
    return 0;
}