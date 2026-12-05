/*
 * ============================================================
 *   RADAR DE DISTANCIA — ESP32 FreeRTOS
 *   Pulso digital TX → equipo RF → eco RX → distancia → Python
 *
 *   FLUJO:
 *   1. Presionas botón
 *   2. Task TX: genera pulso HIGH/LOW en DAC
 *   3. Task RX: escucha eco en ADC con timestamp
 *   4. Task CALC: calcula distancia por tiempo de vuelo
 *   5. Task SERIAL: envía resultado limpio al Python
 *
 *   CONEXIÓN:
 *   ┌─────────────────────────────────────────────┐
 *   │  GPIO 15       → Botón → GND                │
 *   │  GPIO 25 (DAC1)→ Entrada equipo TX (señal)  │
 *   │  GPIO 34 (ADC1)→ Salida equipo RX (eco)     │
 *   │  GND           → GND común con equipos RF   │
 *   └─────────────────────────────────────────────┘
 *
 *   NOTAS:
 *   - GPIO 25: DAC de 8 bits, salida 0–3.3V
 *   - GPIO 34: ADC de 12 bits, solo entrada, 0–3.3V MAX
 *   - Ajusta SOUND_SPEED o RF_SPEED según tu medio
 *   - Ajusta ECHO_THRESHOLD según nivel de señal del RX
 *
 *   Baud rate Serial (Python): 9600
 * ============================================================
 */

#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "driver/dac.h"
#include "driver/adc.h"

// ── Pines ─────────────────────────────────────────────────
#define PIN_BUTTON      15          // Botón disparador
#define PIN_TX_DAC      DAC_CHANNEL_1   // GPIO 25 → equipo TX
#define PIN_RX_ADC      ADC1_CHANNEL_6  // GPIO 34 → equipo RX

// ── Parámetros del pulso ───────────────────────────────────
#define PULSE_AMPLITUDE     255         // 0–255 → 0–3.3V en DAC
#define PULSE_WIDTH_US      500         // Duración del pulso TX (microsegundos)
#define ECHO_TIMEOUT_US     50000UL     // Timeout máximo de espera eco (50 ms)
#define ECHO_THRESHOLD      300         // Valor ADC (0–4095) para detectar eco
                                        // Ajusta según nivel de tu equipo RX
#define ECHO_HOLD_US        100         // El eco debe mantenerse N µs para ser válido

// ── Física ────────────────────────────────────────────────
// Cambia según tu medio de propagación:
// Sonido en aire  → 343.0 m/s
// RF en espacio   → 299792458.0 m/s  (necesitarías resolución de nanosegundos)
// Ultrasonido     → 343.0 m/s
// Si usas RF real a esas distancias, el tiempo será en ns → usar otro método
#define PROPAGATION_SPEED   343.0f      // m/s  (ajustar según tu sistema)

// ── Rango válido ──────────────────────────────────────────
#define DIST_MIN            5.0f        // metros
#define DIST_MAX            100.0f      // metros

// ── Debounce botón ────────────────────────────────────────
#define DEBOUNCE_MS         50

// ── Colas y semáforos FreeRTOS ────────────────────────────
static QueueHandle_t    xQueueResult;       // Resultado distancia float
static SemaphoreHandle_t xSemFire;          // Señal: botón presionado
static SemaphoreHandle_t xMutexSerial;      // Protege Serial

// ── Estructura de resultado ───────────────────────────────
typedef struct {
    float    distance_m;    // Distancia calculada en metros
    uint32_t tof_us;        // Tiempo de vuelo en microsegundos
    bool     valid;         // true = medición válida
    char     error[32];     // Mensaje si no es válida
} MeasureResult_t;

// ── Prototipos ────────────────────────────────────────────
void taskButton  (void* pvParam);
void taskRadar   (void* pvParam);
void taskSerial  (void* pvParam);
void sendToSerial(const char* msg);
float calcDistance(uint32_t tof_us);

// ═════════════════════════════════════════════════════════
//   SETUP
// ═════════════════════════════════════════════════════════
void setup() {
    Serial.begin(9600);
    delay(200);

    // ── GPIO botón ────────────────────────────────────────
    pinMode(PIN_BUTTON, INPUT_PULLUP);

    // ── DAC (TX) ──────────────────────────────────────────
    dac_output_enable(PIN_TX_DAC);
    dac_output_voltage(PIN_TX_DAC, 0);     // Reposo en 0V

    // ── ADC (RX) ──────────────────────────────────────────
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(PIN_RX_ADC, ADC_ATTEN_DB_11);  // 0–3.3V

    // ── FreeRTOS: crear colas y semáforos ─────────────────
    xQueueResult  = xQueueCreate(4, sizeof(MeasureResult_t));
    xSemFire      = xSemaphoreCreateBinary();
    xMutexSerial  = xSemaphoreCreateMutex();

    // ── Crear tareas ──────────────────────────────────────
    // Task botón: Core 1, prioridad baja
    xTaskCreatePinnedToCore(
        taskButton, "BTN",
        2048, NULL, 1, NULL, 1
    );

    // Task radar TX/RX: Core 1, prioridad ALTA (tiempo crítico)
    xTaskCreatePinnedToCore(
        taskRadar, "RADAR",
        4096, NULL, 5, NULL, 1
    );

    // Task serial output: Core 0, prioridad media
    xTaskCreatePinnedToCore(
        taskSerial, "SERIAL",
        2048, NULL, 2, NULL, 0
    );
}

// Loop vacío — todo corre en tareas RTOS
void loop() {
    vTaskDelay(portMAX_DELAY);
}

// ═════════════════════════════════════════════════════════
//   TASK: BOTÓN
//   Detecta pulsación y dispara el semáforo
// ═════════════════════════════════════════════════════════
void taskButton(void* pvParam) {
    bool     lastState    = HIGH;
    uint32_t lastDebounce = 0;

    while (true) {
        bool current = digitalRead(PIN_BUTTON);
        uint32_t now = millis();

        // Flanco de bajada = botón presionado
        if (lastState == HIGH && current == LOW) {
            if ((now - lastDebounce) > DEBOUNCE_MS) {
                lastDebounce = now;
                // Disparar tarea radar
                xSemaphoreGive(xSemFire);
            }
        }
        lastState = current;
        vTaskDelay(pdMS_TO_TICKS(5));   // Revisa cada 5 ms
    }
}

// ═════════════════════════════════════════════════════════
//   TASK: RADAR — TX pulso + RX eco
//   Prioridad alta para máxima precisión temporal
// ═════════════════════════════════════════════════════════
void taskRadar(void* pvParam) {
    MeasureResult_t result;

    while (true) {
        // Esperar señal del botón (bloqueante)
        xSemaphoreTake(xSemFire, portMAX_DELAY);

        // ── Pequeña pausa para estabilizar ────────────────
        vTaskDelay(pdMS_TO_TICKS(10));

        // ── FASE 1: Asegurarse que RX está en silencio ────
        int baseline = adc1_get_raw(PIN_RX_ADC);
        if (baseline > ECHO_THRESHOLD) {
            // Hay ruido/señal antes de disparar → abortar
            result.valid = false;
            result.tof_us = 0;
            result.distance_m = 0;
            snprintf(result.error, sizeof(result.error), "RUIDO_PREVIO:%d", baseline);
            xQueueSend(xQueueResult, &result, 0);
            continue;
        }

        // ── FASE 2: Emitir pulso TX ───────────────────────
        // Deshabilitar interrupciones para precisión µs
        portDISABLE_INTERRUPTS();

        dac_output_voltage(PIN_TX_DAC, PULSE_AMPLITUDE);   // Pulso HIGH
        uint64_t t_tx = esp_timer_get_time();              // Timestamp TX (µs)
        esp_rom_delay_us(PULSE_WIDTH_US);
        dac_output_voltage(PIN_TX_DAC, 0);                 // Pulso LOW

        // ── FASE 3: Escuchar eco en ADC ───────────────────
        bool     echo_found  = false;
        uint64_t t_echo      = 0;
        uint64_t t_start     = esp_timer_get_time();
        uint64_t echo_start  = 0;
        uint32_t hold_count  = 0;

        while ((esp_timer_get_time() - t_start) < ECHO_TIMEOUT_US) {
            int adcVal = adc1_get_raw(PIN_RX_ADC);

            if (adcVal > ECHO_THRESHOLD) {
                if (echo_start == 0) {
                    echo_start = esp_timer_get_time();
                }
                // Verificar que se mantiene (anti-glitch)
                hold_count++;
                if (hold_count >= 3) {
                    t_echo      = echo_start;
                    echo_found  = true;
                    break;
                }
            } else {
                echo_start = 0;
                hold_count = 0;
            }
            esp_rom_delay_us(10);   // Muestrear cada 10 µs
        }

        portENABLE_INTERRUPTS();

        // ── FASE 4: Calcular resultado ────────────────────
        if (echo_found) {
            uint32_t tof = (uint32_t)(t_echo - t_tx);

            // Descontar el ancho del pulso emitido
            if (tof > PULSE_WIDTH_US) tof -= PULSE_WIDTH_US;

            float dist = calcDistance(tof);

            if (dist >= DIST_MIN && dist <= DIST_MAX) {
                result.valid      = true;
                result.tof_us     = tof;
                result.distance_m = dist;
                result.error[0]   = '\0';
            } else {
                result.valid      = false;
                result.tof_us     = tof;
                result.distance_m = dist;
                snprintf(result.error, sizeof(result.error),
                         "FUERA_RANGO:%.2fm", dist);
            }
        } else {
            result.valid      = false;
            result.tof_us     = 0;
            result.distance_m = 0;
            snprintf(result.error, sizeof(result.error), "TIMEOUT_ECO");
        }

        // Enviar resultado a la cola
        xQueueSend(xQueueResult, &result, pdMS_TO_TICKS(10));
    }
}

// ═════════════════════════════════════════════════════════
//   TASK: SERIAL OUTPUT
//   Recibe resultado y envía a Python
// ═════════════════════════════════════════════════════════
void taskSerial(void* pvParam) {
    MeasureResult_t result;

    while (true) {
        // Esperar resultado de la cola
        if (xQueueReceive(xQueueResult, &result, portMAX_DELAY) == pdTRUE) {
            if (result.valid) {
                // Solo el número puro → Python lo lee directo
                Serial.println(result.distance_m, 2);
            }
            // Los errores NO van al Serial para no confundir al Python
            // Si quieres ver errores, descomenta:
            // else { Serial.print("ERR:"); Serial.println(result.error); }
        }
    }
}

// ═════════════════════════════════════════════════════════
//   CÁLCULO DE DISTANCIA
//   Tiempo de vuelo → metros
//   ToF es ida Y vuelta → dividir entre 2
// ═════════════════════════════════════════════════════════
float calcDistance(uint32_t tof_us) {
    float tof_s = (float)tof_us / 1000000.0f;   // µs → segundos
    float dist  = (tof_s * PROPAGATION_SPEED) / 2.0f;  // ida y vuelta ÷ 2
    return dist;
}
