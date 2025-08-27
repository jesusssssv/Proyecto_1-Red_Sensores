/*
 * BANDA_TRANSPORTADORA_I2C_Optimized.c
 * Esclavo I2C OPTIMIZADO para control de banda transportadora con sensores
 * ATMEGA328PB - Microchip Studio
 * DIRECCIÓN I2C: 0x30
 * 
 * MEJORAS IMPLEMENTADAS:
 * - Buffer circular para lecturas de peso
 * - Lectura asíncrona del HX711 con timer
 * - Cache de datos con timestamp
 * - Respuesta inmediata en I2C
 * - Verificación de integridad de datos
 */

#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdio.h>
#include "ServoControl.h"
#include "HX711.h"
#include "I2C_Global.h"

// -----------------------------
// Configuración I2C
// -----------------------------
#define SLAVE_ADDRESS   0x30        
#define CMD_GET_WEIGHT  'W'         
#define CMD_GET_STATE   'S'         
#define CMD_START       'T'         
#define CMD_STOP        'P'         
#define CMD_EMERGENCY   'E'
#define CMD_GET_WEIGHT_FAST 'F'     // NUEVO: Comando para peso rápido desde cache

// -----------------------------
// Definiciones de pines
// -----------------------------
#define MOTOR_PIN   PD5
#define SERVO_PIN   PB1
#define BTN_START   PD3
#define BTN_EMERG   PD4
#define SENSOR_IR   PD2

// -----------------------------
// NUEVAS CONFIGURACIONES PARA OPTIMIZACIÓN
// -----------------------------
#define WEIGHT_BUFFER_SIZE 8        // Buffer circular para lecturas
#define WEIGHT_READ_INTERVAL 100    // Intervalo en ms para lecturas HX711
#define DATA_VALIDITY_TIME 500      // Tiempo en ms que los datos son válidos
#define MAX_I2C_RETRIES 3           // Intentos máximos para I2C

// Estructura para datos de peso con timestamp
typedef struct {
    float weight;
    uint16_t timestamp_ms;
    uint8_t valid;
    uint8_t checksum;
} weight_data_t;

// -----------------------------
// Variables globales optimizadas
// -----------------------------
volatile uint8_t motor_running = 0;    
volatile uint8_t process_active = 0;   
volatile uint8_t emergency_stop = 0;   

// Buffer circular para lecturas de peso
volatile weight_data_t weight_buffer[WEIGHT_BUFFER_SIZE];
volatile uint8_t weight_buffer_head = 0;
volatile uint8_t weight_buffer_tail = 0;
volatile uint8_t weight_buffer_count = 0;

// Cache de datos más reciente
volatile weight_data_t current_weight_cache;
volatile uint16_t system_time_ms = 0;

// Variables I2C mejoradas
volatile uint8_t i2c_command = 0;
volatile uint8_t i2c_data_ready = 0;
volatile uint8_t i2c_response_buffer[8];  // Buffer ampliado
volatile uint8_t i2c_response_length = 0;
volatile uint8_t i2c_buffer_index = 0;
volatile uint8_t i2c_retry_count = 0;

// Timer para lecturas asíncronas de HX711
volatile uint16_t hx711_timer_ms = 0;
volatile uint8_t hx711_reading_in_progress = 0;
volatile uint8_t hx711_ready_for_read = 0;

// Configuración del sensor de peso
#define CALIBRATION_FACTOR 900000.0f    
#define TARGET_WEIGHT_GRAMS 5           

// Variables para control del infrarrojo
volatile uint8_t ir_sensor_enabled = 1;     
volatile uint16_t cooldown_timer = 0;       
volatile uint8_t ir_detected = 0;           
#define COOLDOWN_TIME_MS 3000               
#define COOLDOWN_CYCLES (COOLDOWN_TIME_MS / 50)  

// Estados del sistema
typedef enum {
    STATE_IDLE,
    STATE_MOVING,
    STATE_BOX_DETECTED,
    STATE_WEIGHING,        
    STATE_COOLDOWN,        
    STATE_EMERGENCY
} system_state_t;

volatile system_state_t current_state = STATE_IDLE;

// -----------------------------
// NUEVAS FUNCIONES PARA OPTIMIZACIÓN
// -----------------------------

// Función para calcular checksum simple
uint8_t calculate_checksum(float weight) {
    union {
        float f;
        uint8_t bytes[4];
    } weight_union;
    
    weight_union.f = weight;
    return weight_union.bytes[0] ^ weight_union.bytes[1] ^ 
           weight_union.bytes[2] ^ weight_union.bytes[3];
}

// Función para agregar lectura al buffer circular
void add_weight_to_buffer(float weight) {
    // Prevenir overflow del buffer
    if (weight_buffer_count >= WEIGHT_BUFFER_SIZE) {
        weight_buffer_tail = (weight_buffer_tail + 1) % WEIGHT_BUFFER_SIZE;
        weight_buffer_count--;
    }
    
    // Agregar nueva lectura
    weight_buffer[weight_buffer_head].weight = weight;
    weight_buffer[weight_buffer_head].timestamp_ms = system_time_ms;
    weight_buffer[weight_buffer_head].valid = 1;
    weight_buffer[weight_buffer_head].checksum = calculate_checksum(weight);
    
    weight_buffer_head = (weight_buffer_head + 1) % WEIGHT_BUFFER_SIZE;
    weight_buffer_count++;
    
    // Actualizar cache con el dato más reciente
    current_weight_cache = weight_buffer[(weight_buffer_head - 1 + WEIGHT_BUFFER_SIZE) % WEIGHT_BUFFER_SIZE];
}

// Función para obtener peso promediado del buffer
float get_averaged_weight(void) {
    if (weight_buffer_count == 0) return 0.0f;
    
    float sum = 0.0f;
    uint8_t valid_readings = 0;
    uint8_t current_time = system_time_ms;
    
    // Promediar solo lecturas válidas y recientes
    for (uint8_t i = 0; i < weight_buffer_count; i++) {
        uint8_t index = (weight_buffer_tail + i) % WEIGHT_BUFFER_SIZE;
        
        // Verificar validez temporal (datos no muy antiguos)
        uint16_t age = current_time - weight_buffer[index].timestamp_ms;
        
        if (weight_buffer[index].valid && age < DATA_VALIDITY_TIME) {
            // Verificar integridad con checksum
            if (calculate_checksum(weight_buffer[index].weight) == weight_buffer[index].checksum) {
                sum += weight_buffer[index].weight;
                valid_readings++;
            }
        }
    }
    
    return (valid_readings > 0) ? (sum / valid_readings) : current_weight_cache.weight;
}

// Función para verificar si el cache de peso es válido
uint8_t is_weight_cache_valid(void) {
    uint16_t age = system_time_ms - current_weight_cache.timestamp_ms;
    return (current_weight_cache.valid && age < DATA_VALIDITY_TIME);
}

// Timer interrupt para sistema - cada 1ms
ISR(TIMER0_COMPA_vect) {
    system_time_ms++;
    
    // Control del timer para HX711
    if (hx711_timer_ms > 0) {
        hx711_timer_ms--;
        if (hx711_timer_ms == 0) {
            hx711_ready_for_read = 1;
        }
    }
}

// Inicializar timer del sistema
void init_system_timer(void) {
    // Configurar Timer0 para interrupciones cada 1ms
    // Modo CTC, prescaler 64: (16MHz / 64) / 250 = 1000Hz = 1ms
    TCCR0A = (1 << WGM01);              // CTC mode
    TCCR0B = (1 << CS01) | (1 << CS00); // Prescaler 64
    OCR0A = 249;                        // 250 counts = 1ms
    TIMSK0 |= (1 << OCIE0A);           // Enable interrupt
}

// Función asíncrona para leer HX711
void update_weight_async(void) {
    // Solo iniciar nueva lectura si no hay una en progreso
    if (!hx711_reading_in_progress && hx711_ready_for_read) {
        if (hx711_is_ready()) {
            hx711_reading_in_progress = 1;
            hx711_ready_for_read = 0;
            
            // Lectura rápida (una sola muestra para reducir latencia)
            float weight_kg = hx711_get_units(1);  
            float weight_grams = weight_kg * 1000.0f;
            
            // Filtrar lecturas válidas
            if (weight_grams >= 0 && weight_grams <= 100) {
                add_weight_to_buffer(weight_grams);
            }
            
            hx711_reading_in_progress = 0;
            // Programar próxima lectura
            hx711_timer_ms = WEIGHT_READ_INTERVAL;
        } else {
            // Si HX711 no está listo, intentar nuevamente pronto
            hx711_timer_ms = 10;
        }
    }
}

// -----------------------------
// Funciones de control (optimizadas)
// -----------------------------
static void start_motor(void) {
    if (!emergency_stop) {
        PORTD |= (1 << MOTOR_PIN);
        motor_running = 1;
    }
}

static void stop_motor(void) {
    PORTD &= ~(1 << MOTOR_PIN);
    motor_running = 0;
}

static void open_servo(void) {
    servo_writeA(256);  
}

static void close_servo(void) {
    servo_writeA(0);    
}

static void update_ir_sensor_state(void) {
    switch(current_state) {
        case STATE_IDLE:
        case STATE_MOVING:
            ir_sensor_enabled = 1;
            break;
            
        case STATE_BOX_DETECTED:
        case STATE_WEIGHING:
        case STATE_COOLDOWN:
            ir_sensor_enabled = 0;
            break;
            
        case STATE_EMERGENCY:
            ir_sensor_enabled = 0;
            break;
    }
}

static void handle_cooldown_timer(void) {
    if (current_state == STATE_COOLDOWN) {
        cooldown_timer++;
        
        if (cooldown_timer >= COOLDOWN_CYCLES) {
            cooldown_timer = 0;
            current_state = STATE_MOVING;
        }
    } else {
        cooldown_timer = 0;
    }
}

// -----------------------------
// Funciones I2C optimizadas
// -----------------------------
static void process_i2c_command(void) {
    if (!i2c_data_ready) return;
    
    switch(i2c_command) {
        case CMD_GET_WEIGHT_FAST:
            // NUEVO: Respuesta inmediata desde cache
            {
                union {
                    float f;
                    uint8_t bytes[4];
                } weight_union;
                
                if (is_weight_cache_valid()) {
                    weight_union.f = current_weight_cache.weight;
                } else {
                    weight_union.f = get_averaged_weight();
                }
                
                // Incluir metadata para validación
                for(uint8_t i = 0; i < 4; i++) {
                    i2c_response_buffer[i] = weight_union.bytes[i];
                }
                i2c_response_buffer[4] = current_weight_cache.timestamp_ms & 0xFF;
                i2c_response_buffer[5] = (current_weight_cache.timestamp_ms >> 8) & 0xFF;
                i2c_response_buffer[6] = is_weight_cache_valid() ? 0x01 : 0x00;
                i2c_response_buffer[7] = calculate_checksum(weight_union.f);
                i2c_response_length = 8;
            }
            break;
            
        case CMD_GET_WEIGHT:
            // Respuesta tradicional con peso promediado
            {
                union {
                    float f;
                    uint8_t bytes[4];
                } weight_union;
                
                weight_union.f = get_averaged_weight();
                for(uint8_t i = 0; i < 4; i++) {
                    i2c_response_buffer[i] = weight_union.bytes[i];
                }
                i2c_response_length = 4;
            }
            break;
            
        case CMD_GET_STATE:
            i2c_response_buffer[0] = (uint8_t)current_state;
            i2c_response_buffer[1] = motor_running;
            i2c_response_buffer[2] = emergency_stop;
            i2c_response_buffer[3] = weight_buffer_count; // Nuevo: info del buffer
            i2c_response_buffer[4] = is_weight_cache_valid() ? 0x01 : 0x00;
            i2c_response_length = 5;
            break;
            
        case CMD_START:
            if (current_state == STATE_IDLE && !emergency_stop) {
                current_state = STATE_MOVING;
            }
            i2c_response_buffer[0] = 0x01; // ACK
            i2c_response_length = 1;
            break;
            
        case CMD_STOP:
            if (current_state != STATE_EMERGENCY) {
                current_state = STATE_IDLE;
                stop_motor();
            }
            i2c_response_buffer[0] = 0x01; // ACK
            i2c_response_length = 1;
            break;
            
        case CMD_EMERGENCY:
            emergency_stop = 1;
            current_state = STATE_EMERGENCY;
            i2c_response_buffer[0] = 0x01; // ACK
            i2c_response_length = 1;
            break;
            
        default:
            i2c_response_buffer[0] = 0xFF; // NACK
            i2c_response_length = 1;
            break;
    }
    
    i2c_data_ready = 0;
}

static void init_i2c_slave(void) {
    TWAR = (SLAVE_ADDRESS << 1);
    TWCR = (1 << TWEN) | (1 << TWEA) | (1 << TWIE);
    
    i2c_command = 0;
    i2c_data_ready = 0;
    i2c_response_length = 0;
    i2c_buffer_index = 0;
    i2c_retry_count = 0;
}

// Rutinas de interrupción I2C (sin cambios significativos)
ISR(TWI_vect) {
    uint8_t twi_status = TWSR & 0xF8;
    
    switch(twi_status) {
        case 0x60:  
        case 0x70:  
            i2c_buffer_index = 0;
            TWCR = (1 << TWEN) | (1 << TWIE) | (1 << TWEA) | (1 << TWINT);
            break;
            
        case 0x80:  
        case 0x90:  
            i2c_command = TWDR;
            i2c_data_ready = 1;
            TWCR = (1 << TWEN) | (1 << TWIE) | (1 << TWEA) | (1 << TWINT);
            break;
            
        case 0xA8:  
            i2c_buffer_index = 0;
            if (i2c_response_length > 0) {
                TWDR = i2c_response_buffer[i2c_buffer_index++];
            } else {
                TWDR = 0x00; 
            }
            TWCR = (1 << TWEN) | (1 << TWIE) | (1 << TWEA) | (1 << TWINT);
            break;
            
        case 0xB8:  
            if (i2c_buffer_index < i2c_response_length) {
                TWDR = i2c_response_buffer[i2c_buffer_index++];
                TWCR = (1 << TWEN) | (1 << TWIE) | (1 << TWEA) | (1 << TWINT);
            } else {
                TWCR = (1 << TWEN) | (1 << TWIE) | (1 << TWINT);
            }
            break;
            
        case 0xC0:  
        case 0xC8:  
            TWCR = (1 << TWEN) | (1 << TWIE) | (1 << TWEA) | (1 << TWINT);
            break;
            
        case 0xA0:  
            TWCR = (1 << TWEN) | (1 << TWIE) | (1 << TWEA) | (1 << TWINT);
            break;
            
        default:
            TWCR = (1 << TWEN) | (1 << TWIE) | (1 << TWEA) | (1 << TWINT);
            break;
    }
}

// -----------------------------
// Inicialización de interrupciones externas
// -----------------------------
static void interrupts_init(void) {
    DDRD &= ~((1 << BTN_START) | (1 << BTN_EMERG) | (1 << SENSOR_IR));
    PORTD |= (1 << BTN_START) | (1 << BTN_EMERG) | (1 << SENSOR_IR);
    
    EICRA |= (1 << ISC01);
    EIMSK |= (1 << INT0);
    
    EICRA |= (1 << ISC11);
    EIMSK |= (1 << INT1);
    
    PCICR |= (1 << PCIE2);
    PCMSK2 |= (1 << PCINT20);
}

// Rutinas de interrupción externas
ISR(INT0_vect) {
    if (ir_sensor_enabled && current_state == STATE_MOVING && !emergency_stop) {
        ir_detected = 1;  
    }
}

ISR(INT1_vect) {
    if (current_state == STATE_IDLE && !emergency_stop) {
        current_state = STATE_MOVING;
    }
}

ISR(PCINT2_vect) {
    if (!(PIND & (1 << BTN_EMERG))) {
        emergency_stop = 1;
        current_state = STATE_EMERGENCY;
    }
}

// -----------------------------
// Inicialización del sistema optimizada
// -----------------------------
static void system_init(void) {
    // Configurar motor como salida
    DDRD |= (1 << MOTOR_PIN);
    stop_motor();
    
    // Inicializar servo
    PWM1_init();
    close_servo();
    
    // Inicializar timer del sistema
    init_system_timer();
    
    // Inicializar buffer de peso
    weight_buffer_head = 0;
    weight_buffer_tail = 0;
    weight_buffer_count = 0;
    current_weight_cache.valid = 0;
    
    // Inicializar HX711
    hx711_init();
    _delay_ms(1000);
    hx711_set_scale(CALIBRATION_FACTOR);
    _delay_ms(2000);
    hx711_tare(10);  
    _delay_ms(1000);
    
    // Configurar timer para primera lectura de peso
    hx711_timer_ms = WEIGHT_READ_INTERVAL;
    hx711_reading_in_progress = 0;
    hx711_ready_for_read = 0;
    
    // Inicializar I2C como esclavo
    init_i2c_slave();
    
    // Configurar interrupciones externas
    interrupts_init();
    
    // Habilitar interrupciones globales
    sei(); 
    
    // Variables iniciales
    emergency_stop = 0;
    current_state = STATE_IDLE;
    ir_sensor_enabled = 1;
    cooldown_timer = 0;
    ir_detected = 0;
    system_time_ms = 0;
}

// -----------------------------
// MAIN optimizado
// -----------------------------
int main(void) {
    system_init();
    
    while (1) {
        // CRÍTICO: Actualizar peso asíncrono SIEMPRE
        update_weight_async();
        
        // Procesar comandos I2C
        process_i2c_command();
        
        // Actualizar estado del sensor IR
        update_ir_sensor_state();
        
        // Manejar timer de cooldown
        handle_cooldown_timer();
        
        // Procesar detección de IR
        if (ir_detected) {
            ir_detected = 0;
            if (current_state == STATE_MOVING && ir_sensor_enabled) {
                current_state = STATE_BOX_DETECTED;
            }
        }
        
        switch (current_state) {
            
            case STATE_IDLE:
                stop_motor();
                _delay_ms(10); // Reducido para mejor respuesta
                break;
                
            case STATE_MOVING:
                start_motor();
                _delay_ms(10); // Reducido
                break;
                
            case STATE_BOX_DETECTED:
                stop_motor();
                _delay_ms(500);    // Reducido para mayor velocidad
                
                open_servo();       
                _delay_ms(500);    // Reducido
                
                current_state = STATE_WEIGHING;  
                break;
                
            case STATE_WEIGHING:
                {
                    float current_weight = get_averaged_weight();
                    
                    if (current_weight >= TARGET_WEIGHT_GRAMS) {  
                        close_servo();              
                        _delay_ms(1000);           
                        
                        start_motor();             
                        current_state = STATE_COOLDOWN;  
                        cooldown_timer = 0;        
                    }
                }
                _delay_ms(10); // Ciclo mucho más rápido
                break;
                
            case STATE_COOLDOWN:
                _delay_ms(10); // Ciclo rápido
                break;
                
            case STATE_EMERGENCY:
                stop_motor();
                close_servo();
                
                while (emergency_stop) {
                    update_weight_async(); // Mantener lecturas activas
                    process_i2c_command(); 
                    _delay_ms(50);
                    
                    if (PIND & (1 << BTN_EMERG)) {
                        emergency_stop = 0;
                        current_state = STATE_IDLE;
                    }
                }
                break;
                
            default:
                current_state = STATE_IDLE;
                break;
        }
        
        // Verificar emergencia
        if (emergency_stop && current_state != STATE_EMERGENCY) {
            current_state = STATE_EMERGENCY;
        }
    }
    
    return 0;
}