/*
 * ESP32_Adafruit_Bridge_Bidirectional_Servo_Control_Mejorado.cpp
 * 
 * AMPLIADO: Control de servomotor desde Adafruit IO
 * - TX_RX = "ON": Solo recibe datos del ATMEGA y envía a Adafruit
 * - TX_RX = "OFF": Solo recibe comandos de Adafruit y envía al ATMEGA
 * - Control de servomotor a través del feed "Servo_Angle"
 */

#include <WiFi.h>
#include "AdafruitIO_WiFi.h"

// Configuración WiFi y Adafruit IO
#define IO_USERNAME  "___jes_vv"     // Cambiar por tu username
#define IO_KEY       "aio_xebq97LdvYUl6vQ6tLLa0rEV0iu7"      // Cambiar por tu AIO key
#define WIFI_SSID    "Monse"         // Cambiar por tu WiFi
#define WIFI_PASS    "Monse.123"     // Cambiar por tu contraseña

// Crear instancia de Adafruit IO
AdafruitIO_WiFi io(IO_USERNAME, IO_KEY, WIFI_SSID, WIFI_PASS);

// Feeds para RECIBIR datos del ATMEGA (modo TX_RX = ON)
AdafruitIO_Feed *feedNivel = io.feed("Nivel");
AdafruitIO_Feed *feedPeso = io.feed("Peso");
AdafruitIO_Feed *feedRojo = io.feed("Rojo");
AdafruitIO_Feed *feedVerde = io.feed("Verde");
AdafruitIO_Feed *feedAzul = io.feed("Azul");

// Feeds para ENVIAR comandos al ATMEGA (modo TX_RX = OFF)
AdafruitIO_Feed *feedBotonStart = io.feed("Boton_start");
AdafruitIO_Feed *feedServoAngle = io.feed("Servo_color");  // MEJORADO: Feed para controlar servomotor

// Feed para controlar modo de operación
AdafruitIO_Feed *feedTX_RX = io.feed("TX_RX");

// Protocolo UART - Para RECIBIR del ATMEGA
#define UART_START_BYTE    0xAA
#define UART_END_BYTE      0x55
#define UART_CMD_DISTANCE  'D'
#define UART_CMD_WEIGHT    'W'
#define UART_CMD_COLOR     'C'
#define UART_CMD_STATUS    'S'

// Protocolo UART - Para ENVIAR al ATMEGA
#define UART_CMD_TO_ATMEGA_START     0xBB
#define UART_CMD_TO_ATMEGA_END       0x66
#define UART_CMD_START_BUTTON        'S'  // Comando para botón start
#define UART_CMD_SERVO_CONTROL       'V'  // Comando para control de servo

// Variables para almacenar datos recibidos del ATMEGA
uint16_t distance_mm = 0;
uint16_t weight_g = 0;
uint8_t color_code = 0;
uint8_t device_status = 0;

// Variables de control del sistema
bool tx_rx_mode = true;        // true = TX mode (envía datos), false = RX mode (recibe comandos)
bool start_button_state = false;
bool start_button_changed = false;
uint8_t servo_angle = 90;      // Variable para ángulo del servo (0-180)
bool servo_angle_changed = false;  // Bandera de cambio de servo

// Control de rate limiting para Adafruit IO - OPTIMIZADO
unsigned long lastSendTime = 0;
unsigned long lastReceiveTime = 0;
unsigned long lastCommandSendTime = 0;
const unsigned long sendInterval = 15000;        // 15 segundos entre envíos completos (4 por minuto)
const unsigned long receiveInterval = 5000;      // 5 segundos entre consultas
const unsigned long commandSendInterval = 10000; // 10 segundos entre envíos de comando
const unsigned long feedDelay = 3000;            // 3 segundos entre feeds individuales

// Control inteligente de envíos
bool shouldSendToAdafruit = false;
unsigned long lastDataChangeTime = 0;

// Variables para detectar cambios significativos
uint16_t last_distance_mm = 0;
uint16_t last_weight_g = 0;
uint8_t last_color_code = 255;
uint8_t last_device_status = 255;

// Estados para recepción UART (del ATMEGA)
typedef enum {
    WAIT_START,
    READ_COMMAND,
    READ_DATA,
    CHECK_END
} uart_state_t;

uart_state_t uart_state = WAIT_START;
uint8_t current_command = 0;
uint8_t data_index = 0;
uint8_t data_buffer[4];
bool packet_complete = false;

// Variables para debug
int debug_packets_received = 0;
int debug_packets_sent = 0;

void setup() {
    // Inicializar Serial para debug
    Serial.begin(115200);
    while(!Serial);
    
    Serial.println("ESP32 Adafruit IO Bridge con Control de Servo iniciando...");
    
    // Inicializar UART2 para comunicación con ATMEGA328P
    // RX2 = GPIO16, TX2 = GPIO17
    Serial2.begin(9600, SERIAL_8N1, 16, 17);
    Serial.println("UART2 inicializado en pines 16/17");
    
    // Conectar a Adafruit IO
    Serial.print("Conectando a Adafruit IO");
    io.connect();
    
    // Configurar callbacks para los feeds
    feedTX_RX->onMessage(handleTX_RX);
    feedBotonStart->onMessage(handleBotonStart);
    feedServoAngle->onMessage(handleServoAngle);  // Callback para servo
    
    // Esperar conexión
    while(io.status() < AIO_CONNECTED) {
        Serial.print(".");
        delay(500);
    }
    
    // Conectado exitosamente
    Serial.println();
    Serial.println(io.statusText());
    
    // Obtener estados iniciales
    Serial.println("Obteniendo estados iniciales...");
    feedTX_RX->get();
    delay(1000);
    feedBotonStart->get();
    delay(1000);
    feedServoAngle->get();  // Obtener ángulo inicial del servo
    delay(1000);
    
    Serial.println("Sistema listo.");
    printSystemStatus();
}

// Función para imprimir estado del sistema
void printSystemStatus() {
    Serial.println("=== ESTADO DEL SISTEMA ===");
    Serial.print("Modo TX_RX: ");
    Serial.println(tx_rx_mode ? "ON (Enviando datos a Adafruit)" : "OFF (Recibiendo comandos de Adafruit)");
    Serial.print("Botón Start: ");
    Serial.println(start_button_state ? "ENCENDIDO" : "APAGADO");
    Serial.print("Ángulo Servo: ");
    Serial.print(servo_angle);
    Serial.println("°");
    Serial.print("Paquetes recibidos: ");
    Serial.println(debug_packets_received);
    Serial.print("Comandos enviados: ");
    Serial.println(debug_packets_sent);
    Serial.println("==========================");
}

// Callback para manejar cambios en el feed TX_RX
void handleTX_RX(AdafruitIO_Data *data) {
    Serial.println("=== CAMBIO EN TX_RX ===");
    Serial.print("Valor recibido: '");
    Serial.print(data->value());
    Serial.println("'");
    
    String value_str = String(data->value());
    bool new_mode = false;
    
    if (value_str == "ON" || value_str == "1" || value_str == "true" || 
        value_str == "True" || value_str == "TRUE" || data->toInt() == 1) {
        new_mode = true;
    } else {
        new_mode = false;
    }
    
    if (tx_rx_mode != new_mode) {
        tx_rx_mode = new_mode;
        Serial.print("Modo cambiado a: ");
        Serial.println(tx_rx_mode ? "TX (Enviando datos)" : "RX (Recibiendo comandos)");
        
        // Limpiar buffers de UART cuando cambie el modo
        while(Serial2.available()) {
            Serial2.read();
        }
        uart_state = WAIT_START;
        packet_complete = false;
        
        // Resetear contadores de debug
        debug_packets_received = 0;
        debug_packets_sent = 0;
        
        printSystemStatus();
    }
}

// Callback para manejar cambios en el botón start
void handleBotonStart(AdafruitIO_Data *data) {
    // Solo procesar comandos del botón si estamos en modo RX
    if (tx_rx_mode) {
        Serial.println("Comando de botón ignorado - Sistema en modo TX");
        return;
    }
    
    Serial.println("=== COMANDO DE BOTÓN START ===");
    Serial.print("Valor recibido: '");
    Serial.print(data->value());
    Serial.println("'");
    
    String value_str = String(data->value());
    bool new_state = false;
    
    if (value_str == "ON" || value_str == "1" || value_str == "true" || 
        value_str == "True" || value_str == "TRUE" || data->toInt() == 1) {
        new_state = true;
    } else {
        new_state = false;
    }
    
    if (start_button_state != new_state) {
        start_button_state = new_state;
        start_button_changed = true;
        
        Serial.print("Estado del botón cambiado a: ");
        Serial.println(start_button_state ? "ENCENDIDO" : "APAGADO");
        
        // Marcar que necesita envío inmediato
        lastCommandSendTime = 0; // Forzar envío inmediato
    }
}

// MEJORADO: Callback para manejar cambios en el ángulo del servo
void handleServoAngle(AdafruitIO_Data *data) {
    // Solo procesar comandos del servo si estamos en modo RX
    if (tx_rx_mode) {
        Serial.println("Comando de servo ignorado - Sistema en modo TX");
        return;
    }
    
    Serial.println("=== COMANDO DE SERVO ===");
    Serial.print("Valor recibido: '");
    Serial.print(data->value());
    Serial.println("'");
    
    int new_angle = data->toInt();
    
    // Validar rango del servo (0-180 grados)
    if (new_angle < 0) new_angle = 0;
    if (new_angle > 180) new_angle = 180;
    
    if (servo_angle != new_angle) {
        servo_angle = new_angle;
        servo_angle_changed = true;
        
        Serial.print("Ángulo del servo cambiado a: ");
        Serial.print(servo_angle);
        Serial.println("°");
        
        // Marcar que necesita envío inmediato
        lastCommandSendTime = 0; // Forzar envío inmediato
    }
}

// Función para enviar comando de botón start al ATMEGA328P
void sendStartCommandToATMEGA(bool button_on) {
    Serial.println("=== ENVIANDO COMANDO START AL ATMEGA328P ===");
    Serial.print("Estado del botón: ");
    Serial.println(button_on ? "ENCENDIDO" : "APAGADO");
    
    // Limpiar buffer de recepción antes de enviar
    while(Serial2.available()) {
        Serial2.read();
    }
    
    // Enviar comando START al ATMEGA
    Serial2.write(UART_CMD_TO_ATMEGA_START);
    delay(10);
    Serial2.write(UART_CMD_START_BUTTON);
    delay(10);
    Serial2.write(button_on ? 1 : 0);
    delay(10);
    Serial2.write(UART_CMD_TO_ATMEGA_END);
    
    Serial.println("=== COMANDO START ENVIADO COMPLETAMENTE ===");
    debug_packets_sent++;
    Serial2.flush();
    delay(50);
}

// MEJORADO: Función para enviar comando de servo al ATMEGA328P
void sendServoCommandToATMEGA(uint8_t angle) {
    Serial.println("=== ENVIANDO COMANDO SERVO AL ATMEGA328P ===");
    Serial.print("Ángulo del servo: ");
    Serial.print(angle);
    Serial.println("°");
    
    // Limpiar buffer de recepción antes de enviar
    while(Serial2.available()) {
        Serial2.read();
    }
    
    // Enviar byte de inicio
    Serial2.write(UART_CMD_TO_ATMEGA_START);
    Serial.print("Enviado START: 0x");
    Serial.println(UART_CMD_TO_ATMEGA_START, HEX);
    delay(10);
    
    // Enviar comando de servo
    Serial2.write(UART_CMD_SERVO_CONTROL);
    Serial.print("Enviado CMD: ");
    Serial.println((char)UART_CMD_SERVO_CONTROL);
    delay(10);
    
    // Enviar ángulo del servo
    Serial2.write(angle);
    Serial.print("Enviado ángulo: ");
    Serial.print(angle);
    Serial.println("°");
    delay(10);
    
    // Enviar byte de fin
    Serial2.write(UART_CMD_TO_ATMEGA_END);
    Serial.print("Enviado END: 0x");
    Serial.println(UART_CMD_TO_ATMEGA_END, HEX);
    
    Serial.println("=== COMANDO SERVO ENVIADO COMPLETAMENTE ===");
    
    debug_packets_sent++;
    Serial2.flush();
    delay(50);
}

// Función para procesar bytes recibidos por UART del ATMEGA
void processUARTByte(uint8_t receivedByte) {
    switch (uart_state) {
        case WAIT_START:
            if (receivedByte == UART_START_BYTE) {
                uart_state = READ_COMMAND;
                data_index = 0;
                packet_complete = false;
                Serial.println("-> *** INICIO DE TRAMA DETECTADO ***");
            } else {
                Serial.print("-> Esperando inicio, recibido: 0x");
                Serial.println(receivedByte, HEX);
            }
            break;
            
        case READ_COMMAND:
            current_command = receivedByte;
            data_index = 0;
            uart_state = READ_DATA;
            Serial.print("-> COMANDO RECIBIDO: ");
            Serial.write(current_command);
            Serial.print(" (0x");
            Serial.print(current_command, HEX);
            Serial.println(")");
            break;
            
        case READ_DATA:
            {
                data_buffer[data_index] = receivedByte;
                data_index++;
                
                Serial.print("-> Dato[");
                Serial.print(data_index-1);
                Serial.print("]: 0x");
                Serial.println(receivedByte, HEX);
                
                // Determinar cuántos bytes esperar según el comando
                uint8_t expected_bytes = 0;
                switch (current_command) {
                    case UART_CMD_DISTANCE:
                    case UART_CMD_WEIGHT:
                        expected_bytes = 2;
                        break;
                    case UART_CMD_COLOR:
                    case UART_CMD_STATUS:
                        expected_bytes = 1;
                        break;
                    default:
                        Serial.print("-> COMANDO NO RECONOCIDO: 0x");
                        Serial.println(current_command, HEX);
                        uart_state = WAIT_START;
                        return;
                }
                
                // Si recibimos todos los bytes esperados
                if (data_index >= expected_bytes) {
                    // Procesar los datos según el comando
                    switch (current_command) {
                        case UART_CMD_DISTANCE:
                            distance_mm = (data_buffer[0] << 8) | data_buffer[1];
                            Serial.print("-> DISTANCIA: ");
                            Serial.print(distance_mm);
                            Serial.println(" mm");
                            break;
                            
                        case UART_CMD_WEIGHT:
                            weight_g = (data_buffer[0] << 8) | data_buffer[1];
                            Serial.print("-> PESO: ");
                            Serial.print((float)weight_g / 10.0);
                            Serial.println(" g");
                            break;
                            
                        case UART_CMD_COLOR:
                            color_code = data_buffer[0];
                            Serial.print("-> COLOR: ");
                            Serial.print(color_code);
                            Serial.print(" (");
                            switch(color_code) {
                                case 0: Serial.print("NINGUNO"); break;
                                case 1: Serial.print("ROJO"); break;
                                case 2: Serial.print("VERDE"); break;
                                case 3: Serial.print("AZUL"); break;
                                default: Serial.print("ERROR"); break;
                            }
                            Serial.println(")");
                            break;
                            
                        case UART_CMD_STATUS:
                            device_status = data_buffer[0];
                            Serial.print("-> STATUS: 0x");
                            Serial.print(device_status, HEX);
                            Serial.print(" (VL53:");
                            Serial.print((device_status & 0x01) ? "OK" : "ERR");
                            Serial.print(", TCS:");
                            Serial.print((device_status & 0x02) ? "OK" : "ERR");
                            Serial.print(", Banda:");
                            Serial.print((device_status & 0x04) ? "OK" : "ERR");
                            Serial.print(", Start:");
                            Serial.print((device_status & 0x08) ? "ON" : "OFF");
                            Serial.println(")");
                            break;
                    }
                    
                    // Seguir leyendo más comandos hasta encontrar el byte de fin
                    uart_state = READ_COMMAND;
                    Serial.println("-> Listo para próximo comando o fin de trama");
                }
            }
            break;
            
        case CHECK_END:
            if (receivedByte == UART_END_BYTE) {
                packet_complete = true;
                Serial.println("-> *** FIN DE TRAMA - PAQUETE COMPLETO ***");
                debug_packets_received++;
            }
            uart_state = WAIT_START;
            break;
    }
    
    // Si recibimos el byte de fin en cualquier momento (excepto cuando esperamos inicio)
    if (receivedByte == UART_END_BYTE && uart_state != WAIT_START) {
        packet_complete = true;
        uart_state = WAIT_START;
        Serial.println("-> *** PAQUETE COMPLETO RECIBIDO ***");
        Serial.print("-> Valores finales - Distancia: ");
        Serial.print(distance_mm);
        Serial.print("mm, Peso: ");
        Serial.print((float)weight_g / 10.0);
        Serial.print("g, Color: ");
        Serial.print(color_code);
        Serial.print(", Status: 0x");
        Serial.println(device_status, HEX);
        debug_packets_received++;
    }
}

// Función para detectar cambios significativos en los datos
bool hasSignificantDataChange() {
    bool hasChanged = false;
    
    // Detectar cambio en distancia (>= 10mm de diferencia)
    if (abs((int)distance_mm - (int)last_distance_mm) >= 10) {
        hasChanged = true;
        Serial.print("Cambio significativo en distancia: ");
        Serial.print(last_distance_mm);
        Serial.print(" -> ");
        Serial.println(distance_mm);
    }
    
    // Detectar cambio en peso (>= 5g de diferencia)
    if (abs((int)weight_g - (int)last_weight_g) >= 50) { // 50 = 5g * 10
        hasChanged = true;
        Serial.print("Cambio significativo en peso: ");
        Serial.print((float)last_weight_g / 10.0);
        Serial.print(" -> ");
        Serial.println((float)weight_g / 10.0);
    }
    
    // Detectar cambio en color
    if (color_code != last_color_code) {
        hasChanged = true;
        Serial.print("Cambio en color: ");
        Serial.print(last_color_code);
        Serial.print(" -> ");
        Serial.println(color_code);
    }
    
    // Detectar cambio en estado de dispositivos
    if (device_status != last_device_status) {
        hasChanged = true;
        Serial.print("Cambio en estado: 0x");
        Serial.print(last_device_status, HEX);
        Serial.print(" -> 0x");
        Serial.println(device_status, HEX);
    }
    
    return hasChanged;
}

// Función para actualizar valores anteriores
void updateLastValues() {
    last_distance_mm = distance_mm;
    last_weight_g = weight_g;
    last_color_code = color_code;
    last_device_status = device_status;
}

void sendDataToAdafruitIO() {
    Serial.println("=== Enviando datos a Adafruit IO ===");
    
    // Enviar distancia (nivel) si es válida
    if (distance_mm > 0 && distance_mm < 2000) {
        Serial.print("Enviando Nivel: ");
        Serial.print(distance_mm);
        Serial.println(" mm");
        feedNivel->save(distance_mm);
        delay(1000);
    }
    
    // Enviar peso si es válido
    if (weight_g >= 0 && weight_g < 99990) {
        float peso_gramos = (float)weight_g / 10.0;
        Serial.print("Enviando Peso: ");
        Serial.print(peso_gramos);
        Serial.println(" g");
        feedPeso->save(peso_gramos);
        delay(1000);
    }
    
    // Manejar colores - resetear todos primero
    Serial.println("Reseteando colores...");
    feedRojo->save(0);
    delay(1000);
    feedVerde->save(0);
    delay(1000);
    feedAzul->save(0);
    delay(1000);
    
    // Activar el color detectado
    switch (color_code) {
        case 1: // Rojo
            Serial.println("Activando color ROJO");
            feedRojo->save(1);
            break;
        case 2: // Verde
            Serial.println("Activando color VERDE");
            feedVerde->save(1);
            break;
        case 3: // Azul
            Serial.println("Activando color AZUL");
            feedAzul->save(1);
            break;
        default:
            Serial.println("Sin color detectado o error");
            break;
    }
    
    Serial.println("=== Envío completado ===");
}

// Función para consultar comandos de Adafruit IO
void checkAdafruitCommands() {
    // Solo consultar si estamos en modo RX
    if (tx_rx_mode) {
        return;
    }
    
    Serial.println("Consultando comandos de Adafruit IO...");
    feedBotonStart->get();
    feedServoAngle->get();  // Consultar el servo
}

void loop() {
    // Mantener conexión con Adafruit IO
    io.run();
    
    // Verificar estado de conexión
    if(io.status() < AIO_CONNECTED) {
        Serial.println("Perdida de conexión con Adafruit IO. Reintentando...");
        while(io.status() < AIO_CONNECTED) {
            Serial.print(".");
            delay(500);
        }
        Serial.println(" Reconectado!");
    }
    
    unsigned long currentTime = millis();
    
    // MODO TX: Recibir datos del ATMEGA y enviar a Adafruit
    if (tx_rx_mode) {
        // Debug de buffer UART
        static unsigned long lastDebugPrint = 0;
        if (currentTime - lastDebugPrint >= 10000) { // Cada 10 segundos
            Serial.print("DEBUG - Buffer UART2 disponible: ");
            Serial.print(Serial2.available());
            Serial.print(" bytes, Estado UART: ");
            Serial.print(uart_state);
            Serial.print(", Paquetes completos: ");
            Serial.println(debug_packets_received);
            lastDebugPrint = currentTime;
        }
        
        // Leer datos del UART2 (del ATMEGA) con timeout
        int bytes_read_this_cycle = 0;
        while (Serial2.available() && bytes_read_this_cycle < 50) { // Limitar lectura por ciclo
            uint8_t receivedByte = Serial2.read();
            bytes_read_this_cycle++;
            
            Serial.print("RX[");
            Serial.print(bytes_read_this_cycle);
            Serial.print("]: 0x");
            Serial.print(receivedByte, HEX);
            Serial.print(" ('");
            if(receivedByte >= 32 && receivedByte < 127) {
                Serial.write(receivedByte);
            } else {
                Serial.print("?");
            }
            Serial.print("') Estado:");
            Serial.println(uart_state);
            
            processUARTByte(receivedByte);
        }
        
        // Timeout para paquetes incompletos
        static unsigned long last_byte_time = 0;
        if (Serial2.available() > 0 || uart_state != WAIT_START) {
            last_byte_time = currentTime;
        } else if (currentTime - last_byte_time > 2000 && uart_state != WAIT_START) {
            // Timeout - resetear máquina de estados
            Serial.println("TIMEOUT: Reseteando máquina de estados UART");
            uart_state = WAIT_START;
            packet_complete = false;
        }
        
        // Enviar datos a Adafruit IO con control de rate limiting OPTIMIZADO
        if (packet_complete) {
            // Detectar si hay cambios significativos
            bool hasChanges = hasSignificantDataChange();
            unsigned long timeSinceLastSend = currentTime - lastSendTime;
            
            if (hasChanges) {
                lastDataChangeTime = currentTime;
                shouldSendToAdafruit = true;
                Serial.println("CAMBIOS DETECTADOS - Marcando para envío");
            }
            
            // Enviar si hay cambios y ha pasado el tiempo mínimo, O si ha pasado mucho tiempo sin envío
            if ((shouldSendToAdafruit && timeSinceLastSend >= sendInterval) || 
                timeSinceLastSend >= 30000) { // Forzar envío cada 30 segundos máximo
                
                if (timeSinceLastSend >= 30000) {
                    Serial.println("ENVÍO FORZADO - 30 segundos sin actualizar");
                }
                
                sendDataToAdafruitIO();
                lastSendTime = currentTime;
                shouldSendToAdafruit = false;
                packet_complete = false;
                updateLastValues();  // Actualizar valores de referencia
            } else {
                Serial.print("Esperando para envío... Tiempo restante: ");
                Serial.print((sendInterval - timeSinceLastSend) / 1000);
                Serial.println(" segundos");
                packet_complete = false; // Marcar como procesado aunque no se envíe
            }
        }
    }
    
    // MODO RX: Consultar comandos de Adafruit y enviar al ATMEGA
    else {
        // Consultar comandos periódicamente
        if (currentTime - lastReceiveTime >= receiveInterval) {
            checkAdafruitCommands();
            lastReceiveTime = currentTime;
        }
        
        // Enviar comandos si hay cambios o cada cierto tiempo
        if ((start_button_changed || servo_angle_changed) || 
            (currentTime - lastCommandSendTime >= commandSendInterval)) {
            
            // Enviar comando de servo si cambió
            if (servo_angle_changed || (currentTime - lastCommandSendTime >= commandSendInterval)) {
                sendServoCommandToATMEGA(servo_angle);
                servo_angle_changed = false;
                delay(500); // Pausa entre comandos
            }
            
            // Enviar comando de botón start si cambió
            if (start_button_changed || (currentTime - lastCommandSendTime >= commandSendInterval)) {
                sendStartCommandToATMEGA(start_button_state);
                start_button_changed = false;
            }
            
            lastCommandSendTime = currentTime;
        }
        
        // Limpiar buffer UART2 para evitar datos antiguos del ATMEGA
        while (Serial2.available()) {
            Serial2.read();
        }
    }
    
    // Imprimir estado cada 60 segundos
    static unsigned long lastStatusPrint = 0;
    if (currentTime - lastStatusPrint >= 60000) {
        printSystemStatus();
        
        // Mostrar estadísticas de rate limiting
        Serial.println("=== ESTADÍSTICAS DE ENVÍO ===");
        Serial.print("Último envío hace: ");
        Serial.print((currentTime - lastSendTime) / 1000);
        Serial.println(" segundos");
        Serial.print("Último cambio hace: ");
        Serial.print((currentTime - lastDataChangeTime) / 1000);
        Serial.println(" segundos");
        Serial.print("Pendiente de envío: ");
        Serial.println(shouldSendToAdafruit ? "SÍ" : "NO");
        Serial.println("============================");
        
        lastStatusPrint = currentTime;
    }
    
    // Pequeña pausa para no saturar el loop
    delay(50);
}