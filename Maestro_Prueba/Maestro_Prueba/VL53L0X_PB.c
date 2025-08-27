/*
 * VL53L0X_PB_Improved.c
 *
 * Implementación mejorada de la librería para sensor VL53L0X
 * Manejo robusto de errores I2C y timeouts
 */ 
#include "VL53L0X_PB.h"

static uint8_t last_error = VL53L0X_ERROR_NONE;
static uint8_t device_ready = 0;

// Función helper para verificar si el dispositivo responde
uint8_t VL53L0X_DevicePresent(void) {
    uint8_t model_id = VL53L0X_ReadByte(VL53L0X_REG_IDENTIFICATION_MODEL_ID);
    return (model_id == 0xEE);
}

// Inicialización mejorada del sensor VL53L0X
uint8_t VL53L0X_Init(void) {
    uint8_t retry_count = 0;
    uint8_t model_id;
    
    last_error = VL53L0X_ERROR_NONE;
    device_ready = 0;
    
    // Verificar comunicación con reintentos
    while (retry_count < 5) {
        model_id = VL53L0X_ReadByte(VL53L0X_REG_IDENTIFICATION_MODEL_ID);
        
        if (model_id == 0xEE) {
            break; // Dispositivo encontrado
        }
        
        retry_count++;
        _delay_ms(100);
    }
    
    if (model_id != 0xEE) {
        last_error = VL53L0X_ERROR_INIT;
        return 0; // Error: sensor no encontrado después de reintentos
    }
    
    // Configuración básica del sensor con verificación de errores
    if (!VL53L0X_WriteByte(0x80, 0x01)) {
        last_error = VL53L0X_ERROR_I2C;
        return 0;
    }
    _delay_ms(10);
    
    if (!VL53L0X_WriteByte(0xFF, 0x01)) {
        last_error = VL53L0X_ERROR_I2C;
        return 0;
    }
    _delay_ms(10);
    
    if (!VL53L0X_WriteByte(0x00, 0x00)) {
        last_error = VL53L0X_ERROR_I2C;
        return 0;
    }
    _delay_ms(10);
    
    if (!VL53L0X_WriteByte(0x91, 0x3C)) {
        last_error = VL53L0X_ERROR_I2C;
        return 0;
    }
    _delay_ms(10);
    
    if (!VL53L0X_WriteByte(0x00, 0x01)) {
        last_error = VL53L0X_ERROR_I2C;
        return 0;
    }
    _delay_ms(10);
    
    if (!VL53L0X_WriteByte(0xFF, 0x00)) {
        last_error = VL53L0X_ERROR_I2C;
        return 0;
    }
    _delay_ms(10);
    
    if (!VL53L0X_WriteByte(0x80, 0x00)) {
        last_error = VL53L0X_ERROR_I2C;
        return 0;
    }
    _delay_ms(10);
    
    // Configurar para medición continua
    if (!VL53L0X_WriteByte(VL53L0X_REG_SYSRANGE_START, 0x02)) {
        last_error = VL53L0X_ERROR_I2C;
        return 0;
    }
    
    _delay_ms(50); // Tiempo adicional para estabilización
    device_ready = 1;
    return 1; // Inicialización exitosa
}

// Leer un byte de un registro específico con manejo de errores
uint8_t VL53L0X_ReadByte(uint8_t reg) {
    uint8_t data;
    uint8_t retry_count = 0;
    
    while (retry_count < 3) {
        data = I2C_ReadRegister(VL53L0X_ADDRESS, reg);
        
        // Verificar si la comunicación fue exitosa
        // En caso de error I2C, I2C_ReadRegister debería retornar 0xFF
        // Pero 0xFF puede ser un valor válido, así que hacemos una verificación adicional
        if (retry_count == 0 && data != 0xFF) {
            return data; // Primera lectura exitosa
        }
        
        // Si es 0xFF, intentar una segunda lectura para confirmar
        if (retry_count == 1) {
            uint8_t verify_data = I2C_ReadRegister(VL53L0X_ADDRESS, reg);
            if (data == verify_data) {
                return data; // Valor confirmado
            }
        }
        
        retry_count++;
        _delay_ms(10);
    }
    
    last_error = VL53L0X_ERROR_I2C;
    return 0xFF; // Error después de todos los reintentos
}

// Escribir un byte a un registro específico con reintentos
uint8_t VL53L0X_WriteByte(uint8_t reg, uint8_t data) {
    uint8_t result;
    uint8_t retry_count = 0;
    
    while (retry_count < 3) {
        result = I2C_WriteRegister(VL53L0X_ADDRESS, reg, data);
        
        if (result == 0) {
            return 1; // Éxito
        }
        
        retry_count++;
        _delay_ms(10);
    }
    
    last_error = VL53L0X_ERROR_I2C;
    return 0; // Error después de todos los reintentos
}

// Leer distancia en milímetros con manejo robusto de errores
uint16_t VL53L0X_ReadDistance(void) {
    uint16_t distance = 0;
    uint8_t timeout = 150; // Timeout aumentado a ~150ms
    uint8_t buffer[2];
    
    if (!device_ready) {
        last_error = VL53L0X_ERROR_INIT;
        return 0xFFFF;
    }
    
    last_error = VL53L0X_ERROR_NONE;
    
    // Esperar a que la medición esté lista (con timeout)
    while (!VL53L0X_DataReady() && timeout > 0) {
        _delay_ms(1);
        timeout--;
    }
    
    if (timeout == 0) {
        last_error = VL53L0X_ERROR_TIMEOUT;
        return 0xFFFF; // Error de timeout
    }
    
    // Leer los bytes de distancia usando la función de alto nivel
    uint8_t bytes_read = I2C_ReadMultiple(VL53L0X_ADDRESS, 0x1E, buffer, 2);
    
    if (bytes_read == 2) {
        distance = (buffer[0] << 8) | buffer[1];
        
        // Verificar si la distancia es válida (rango típico del VL53L0X)
        if (distance > 8190) { // Máximo rango teórico del sensor
            last_error = VL53L0X_ERROR_RANGE;
            return 0xFFFF;
        }
    } else {
        last_error = VL53L0X_ERROR_I2C;
        return 0xFFFF;
    }
    
    // Limpiar el flag de interrupción
    if (!VL53L0X_WriteByte(VL53L0X_REG_RESULT_INTERRUPT_STATUS, 0x01)) {
        // Error al limpiar flag, pero la distancia es válida
        // No retornamos error aquí
    }
    
    return distance;
}

// Verificar si hay datos listos con timeout
uint8_t VL53L0X_DataReady(void) {
    uint8_t status = VL53L0X_ReadByte(VL53L0X_REG_RESULT_RANGE_STATUS);
    
    if (last_error != VL53L0X_ERROR_NONE) {
        return 0; // Error en comunicación
    }
    
    return (status & 0x01);
}

// Iniciar una nueva medición
void VL53L0X_StartMeasurement(void) {
    if (device_ready) {
        VL53L0X_WriteByte(VL53L0X_REG_SYSRANGE_START, 0x01);
    }
}

// Obtener último error
uint8_t VL53L0X_GetLastError(void) {
    return last_error;
}

// Función para reiniciar el dispositivo en caso de errores persistentes
uint8_t VL53L0X_Reset(void) {
    device_ready = 0;
    last_error = VL53L0X_ERROR_NONE;
    
    _delay_ms(100); // Pausa antes de reinicializar
    
    return VL53L0X_Init();
}

// Verificar si el dispositivo está funcionando correctamente
uint8_t VL53L0X_IsReady(void) {
    return device_ready && VL53L0X_DevicePresent();
}