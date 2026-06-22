/**
 * ============================================================
 *  REAL-TIME PATIENT VITAL SIGNS MONITOR
 *  Platform  : STM32F411CEU6 (WeAct BlackPill V2.0) + PlatformIO
 *  Framework : Arduino (STM32duino) + STM32duino FreeRTOS
 *  Tema CLO3 : Biomedical & Health Monitoring (IoT Wearable)
 * ============================================================
 *
 *  TASK ARCHITECTURE:
 *  ┌─────────────────────┬──────────┬────────┬────────────────────────────┐
 *  │ Task                │ Priority │ Period │ Fungsi                     │
 *  ├─────────────────────┼──────────┼────────┼────────────────────────────┤
 *  │ vTaskAlarm          │    5     │ event  │ Buzzer jika nilai kritis   │
 *  │ vTaskSensorSpO2     │    4     │ 100ms  │ Baca SpO2 & Heart Rate     │
 *  │ vTaskProcessing     │    3     │ 200ms  │ Analisis & deteksi anomali │
 *  │ vTaskSensorTemp     │    3     │ 500ms  │ Baca suhu tubuh            │
 *  │ vTaskDisplay        │    2     │ 500ms  │ Output serial (USB CDC)    │
 *  └─────────────────────┴──────────┴────────┴────────────────────────────┘
 *
 *  SINKRONISASI (4 mekanisme, >= 2 syarat rubrik):
 *  - Queue              : SpO2Task & TempTask → ProcessingTask (data sensor)
 *  - Mutex               : Proteksi shared g_result (Processing/Display/Alarm)
 *  - Binary Semaphore     : ISR emergency button → AlarmTask (deferred ISR)
 *  - Task Notification    : ProcessingTask → AlarmTask (pengganti EventGroup,
 *                            dipakai karena modul event_groups.c TIDAK ter-link
 *                            di STM32duino FreeRTOS 10.3.3 — lihat catatan di
 *                            bawah). Bit mask dikirim lewat notification value,
 *                            fungsinya setara dengan EventGroup multi-flag.
 *  ============================================================
 *  PIN MAPPING — STM32F411CEU6
 *  ============================================================
 *  PA0  → Emergency Button (EXTI interrupt, pull-up internal)
 *  PA1  → Buzzer (active buzzer, digital output)
 *  PB13 → LED Alarm (eksternal, aktif-HIGH)
 *  PB12 → LED Normal (eksternal, aktif-HIGH)
 *  PA4  → ADC1_IN4  → Potensiometer simulasi SpO2
 *  PA5  → ADC1_IN5  → Potensiometer simulasi Suhu
 *  PA6  → ADC1_IN6  → Potensiometer simulasi Heart Rate
 *  ============================================================
 */

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <trcRecorder.h>


// ─────────────────────────────────────────────
//  PIN DEFINITIONS — STM32F411CEU6 BlackPill
// ─────────────────────────────────────────────
#define PIN_EMERGENCY_BTN   PA0    // Push button → EXTI ISR
#define PIN_BUZZER          PA1    // Active buzzer (alarm)
#define PIN_LED_ALARM       PB13   // LED merah eksternal (aktif-HIGH)
#define PIN_LED_NORMAL      PB12   // LED hijau eksternal (aktif-HIGH)
#define PIN_POT_SPO2        PA4    // ADC1_IN4 — simulasi SpO2
#define PIN_POT_TEMP        PA5    // ADC1_IN5 — simulasi Suhu
#define PIN_POT_HR          PA6    // ADC1_IN6 — simulasi Heart Rate

// ─────────────────────────────────────────────
//  THRESHOLDS (nilai normal tanda vital)
// ─────────────────────────────────────────────
#define SPO2_MIN        90      // % (< 90 = hipoksia)
#define TEMP_MIN        36.0f   // °C
#define TEMP_MAX        37.8f   // °C (> 37.8 = demam)
#define HR_MIN          50      // bpm
#define HR_MAX         120      // bpm

// ─────────────────────────────────────────────
//  NOTIFICATION BITS (pengganti EventGroup bits)
//  Dikirim via xTaskNotify(handle, bits, eSetBits)
// ─────────────────────────────────────────────
#define EVT_SPO2_LOW    (1UL << 0)
#define EVT_TEMP_HIGH   (1UL << 1)
#define EVT_HR_LOW      (1UL << 2)
#define EVT_EMERGENCY   (1UL << 3)
#define EVT_ALL_CLEAR   (1UL << 4)
#define EVT_ALL_MASK    (EVT_SPO2_LOW | EVT_TEMP_HIGH | EVT_HR_LOW | \
                          EVT_EMERGENCY | EVT_ALL_CLEAR)

// ─────────────────────────────────────────────
//  TASK PERIODS (dalam ms)
// ─────────────────────────────────────────────
#define PERIOD_SPO2     100
#define PERIOD_TEMP     500
#define PERIOD_PROC     200
#define PERIOD_DISP     1000

// ─────────────────────────────────────────────
//  DATA STRUCTURES
// ─────────────────────────────────────────────
typedef enum {
    SENSOR_SPO2_HR = 0,
    SENSOR_TEMP    = 1
} SensorType_t;

typedef struct {
    SensorType_t type;
    float        value1;   // SpO2 (%) atau Suhu (°C)
    float        value2;   // Heart Rate (bpm) — hanya untuk SpO2 packet
    uint32_t     timestamp_ms;
} SensorData_t;

typedef struct {
    float    spo2;
    float    heart_rate;
    float    temperature;
    float    spo2_avg;
    float    hr_avg;
    bool     alarm_spo2;
    bool     alarm_temp;
    bool     alarm_hr;
    bool     alarm_emergency;
    uint32_t last_update_ms;
} VitalResult_t;

// ─────────────────────────────────────────────
//  RTOS OBJECTS  (static allocation)
// ─────────────────────────────────────────────
static QueueHandle_t     xQueueSensor;
static SemaphoreHandle_t xMutexResult;
static SemaphoreHandle_t xSemEmergency;

static TaskHandle_t hSpO2Task, hTempTask, hProcTask, hDispTask, hAlarmTask;

static VitalResult_t g_result = {0};

// ─────────────────────────────────────────────
//  STACK MONITORING helper
// ─────────────────────────────────────────────
static void printStackWatermark(const char* name, TaskHandle_t h) {
    UBaseType_t hwm = uxTaskGetStackHighWaterMark(h);
    Serial.print("[STACK] ");
    Serial.print(name);
    Serial.print(" : ");
    Serial.print(hwm);
    Serial.println(" words remaining");
}

// ─────────────────────────────────────────────
//  ISR — Emergency Button (EXTI0, deferred ke AlarmTask)
// ─────────────────────────────────────────────
void ISR_EmergencyButton() {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    BaseType_t xHigherPriorityTaskWoken2 = pdFALSE;

    xSemaphoreGiveFromISR(xSemEmergency, &xHigherPriorityTaskWoken);

    xTaskNotifyFromISR(hAlarmTask, EVT_EMERGENCY, eSetBits,
                        &xHigherPriorityTaskWoken2);

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken || xHigherPriorityTaskWoken2);
}

// ─────────────────────────────────────────────
//  TASK 1: vTaskSensorSpO2  (Priority 4)
//  Period: 100ms
// ─────────────────────────────────────────────
void vTaskSensorSpO2(void* pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(PERIOD_SPO2);

    float spo2_buf[5] = {98, 98, 98, 98, 98};
    float hr_buf[5]   = {75, 75, 75, 75, 75};
    uint8_t idx = 0;

    Serial.println("[SpO2Task] Started - Period: 100ms, Priority: 4");

    for (;;) {
        int rawSpO2 = analogRead(PIN_POT_SPO2);
        int rawHR   = analogRead(PIN_POT_HR);

        float spo2 = map(rawSpO2, 0, 4095, 85, 100);
        float hr   = map(rawHR,   0, 4095, 40, 130);

        spo2_buf[idx] = spo2;
        hr_buf[idx]   = hr;
        idx = (idx + 1) % 5;

        float avg_spo2 = 0, avg_hr = 0;
        for (int i = 0; i < 5; i++) {
            avg_spo2 += spo2_buf[i];
            avg_hr   += hr_buf[i];
        }
        avg_spo2 /= 5.0f;
        avg_hr   /= 5.0f;

        SensorData_t pkt;
        pkt.type         = SENSOR_SPO2_HR;
        pkt.value1       = spo2;
        pkt.value2       = hr;
        pkt.timestamp_ms = millis();

        if (xQueueSend(xQueueSensor, &pkt, pdMS_TO_TICKS(10)) != pdTRUE) {
            Serial.println("[SpO2Task] WARNING: Queue full!");
        }

        if (xSemaphoreTake(xMutexResult, pdMS_TO_TICKS(10)) == pdTRUE) {
            g_result.spo2_avg = avg_spo2;
            g_result.hr_avg   = avg_hr;
            xSemaphoreGive(xMutexResult);
        }

        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// ─────────────────────────────────────────────
//  TASK 2: vTaskSensorTemp  (Priority 3)
//  Period: 500ms
// ─────────────────────────────────────────────
void vTaskSensorTemp(void* pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(PERIOD_TEMP);

    Serial.println("[TempTask] Started - Period: 500ms, Priority: 3");

    for (;;) {
        int rawTemp = analogRead(PIN_POT_TEMP);
        float temp  = 35.0f + ((float)rawTemp / 4095.0f) * 5.0f;

        SensorData_t pkt;
        pkt.type         = SENSOR_TEMP;
        pkt.value1       = temp;
        pkt.value2       = 0;
        pkt.timestamp_ms = millis();

        if (xQueueSend(xQueueSensor, &pkt, pdMS_TO_TICKS(10)) != pdTRUE) {
            Serial.println("[TempTask] WARNING: Queue full!");
        }

        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// ─────────────────────────────────────────────
//  TASK 3: vTaskProcessing  (Priority 3)
//  Period: 200ms
//  Mengirim notification bits ke AlarmTask (pengganti EventGroup)
// ─────────────────────────────────────────────
void vTaskProcessing(void* pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(PERIOD_PROC);

    SensorData_t incoming;

    Serial.println("[ProcTask] Started - Period: 200ms, Priority: 3");

    for (;;) {
        while (xQueueReceive(xQueueSensor, &incoming, 0) == pdTRUE) {
            if (xSemaphoreTake(xMutexResult, pdMS_TO_TICKS(20)) == pdTRUE) {

                if (incoming.type == SENSOR_SPO2_HR) {
                    g_result.spo2       = incoming.value1;
                    g_result.heart_rate = incoming.value2;
                } else if (incoming.type == SENSOR_TEMP) {
                    g_result.temperature = incoming.value1;
                }
                g_result.last_update_ms = incoming.timestamp_ms;

                g_result.alarm_spo2 = (g_result.spo2 < SPO2_MIN);
                g_result.alarm_temp = (g_result.temperature > TEMP_MAX ||
                                       g_result.temperature < TEMP_MIN);
                g_result.alarm_hr   = (g_result.heart_rate < HR_MIN ||
                                       g_result.heart_rate > HR_MAX);

                xSemaphoreGive(xMutexResult);
            }
        }

        // Bangun bit mask kondisi alarm, kirim sebagai task notification
        uint32_t bits = 0;
        if (xSemaphoreTake(xMutexResult, pdMS_TO_TICKS(10)) == pdTRUE) {
            if (g_result.alarm_spo2) bits |= EVT_SPO2_LOW;
            if (g_result.alarm_temp) bits |= EVT_TEMP_HIGH;
            if (g_result.alarm_hr)   bits |= EVT_HR_LOW;
            xSemaphoreGive(xMutexResult);
        }

        if (bits != 0) {
            xTaskNotify(hAlarmTask, bits, eSetBits);
        } else {
            xTaskNotify(hAlarmTask, EVT_ALL_CLEAR, eSetBits);
        }

        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// ─────────────────────────────────────────────
//  TASK 4: vTaskDisplay  (Priority 2)
//  Period: 500ms
//  Output: USB CDC Serial (native USB STM32F411)
// ─────────────────────────────────────────────
void vTaskDisplay(void* pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(PERIOD_DISP);

    Serial.println("[DispTask] Started - Period: 500ms, Priority: 2");

    for (;;) {
        VitalResult_t snap;
        if (xSemaphoreTake(xMutexResult, pdMS_TO_TICKS(15)) == pdTRUE) {
            snap = g_result;
            xSemaphoreGive(xMutexResult);
        }

        Serial.println("================================");
        Serial.print("[");
        Serial.print(millis());
        Serial.println(" ms] VITAL SIGNS MONITOR");
        Serial.println("--------------------------------");

        Serial.print("SpO2       : ");
        Serial.print(snap.spo2, 1);
        Serial.print(" %  (avg: ");
        Serial.print(snap.spo2_avg, 1);
        Serial.print("%) ");
        Serial.println(snap.alarm_spo2 ? "  >> LOW! <<" : "  OK");

        Serial.print("Heart Rate : ");
        Serial.print(snap.heart_rate, 1);
        Serial.print(" bpm (avg: ");
        Serial.print(snap.hr_avg, 1);
        Serial.print(") ");
        Serial.println(snap.alarm_hr ? "  >> ABNORMAL! <<" : "  OK");

        Serial.print("Temp       : ");
        Serial.print(snap.temperature, 2);
        Serial.print(" C ");
        Serial.println(snap.alarm_temp ? "  >> ABNORMAL! <<" : "  OK");
        Serial.println("================================");

        bool anyAlarm = snap.alarm_spo2 || snap.alarm_temp || snap.alarm_hr
                     || snap.alarm_emergency;

        // Kedua LED eksternal bersifat AKTIF-HIGH
        digitalWrite(PIN_LED_ALARM,  anyAlarm ? HIGH : LOW);
        digitalWrite(PIN_LED_NORMAL, anyAlarm ? LOW  : HIGH);

        static uint32_t lastStack = 0;
        if (millis() - lastStack > 10000) {
            lastStack = millis();
            Serial.println("\n--- STACK WATERMARK REPORT ---");
            printStackWatermark("vTaskSensorSpO2", hSpO2Task);
            printStackWatermark("vTaskSensorTemp", hTempTask);
            printStackWatermark("vTaskProcessing", hProcTask);
            printStackWatermark("vTaskDisplay",    hDispTask);
            printStackWatermark("vTaskAlarm",      hAlarmTask);
            Serial.print("Free Heap: ");
            Serial.print(xPortGetFreeHeapSize());
            Serial.println(" bytes\n");
        }

        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// ─────────────────────────────────────────────
//  TASK 5: vTaskAlarm  (Priority 5 - tertinggi)
//  Event-driven via xTaskNotifyWait (pengganti EventGroup)
// ─────────────────────────────────────────────
void vTaskAlarm(void* pvParameters) {
    uint32_t notifiedBits;

    Serial.println("[AlarmTask] Started - Event-driven, Priority: 5");

    for (;;) {
        // ── Deferred ISR: cek binary semaphore dari ISR emergency ──
        if (xSemaphoreTake(xSemEmergency, 0) == pdTRUE) {
            Serial.println("[AlarmTask] EMERGENCY BUTTON PRESSED!");
            if (xSemaphoreTake(xMutexResult, pdMS_TO_TICKS(10)) == pdTRUE) {
                g_result.alarm_emergency = true;
                xSemaphoreGive(xMutexResult);
            }
            for (int i = 0; i < 3; i++) {
                digitalWrite(PIN_BUZZER, HIGH);
                vTaskDelay(pdMS_TO_TICKS(300));
                digitalWrite(PIN_BUZZER, LOW);
                vTaskDelay(pdMS_TO_TICKS(100));
            }
        }

        // ── Tunggu notification bits (pengganti xEventGroupWaitBits) ──
        // pdTRUE di parameter ulClearBitsOnExit = bits di-clear stlh dibaca
        notifiedBits = 0;
        BaseType_t got = xTaskNotifyWait(
            0x00,            // jangan clear bit on entry
            EVT_ALL_MASK,    // clear semua bit relevan on exit
            &notifiedBits,
            pdMS_TO_TICKS(100)
        );

        if (got != pdTRUE) {
            continue;  // timeout, tidak ada notification baru
        }

        if (notifiedBits & EVT_SPO2_LOW) {
            Serial.println("[AlarmTask] ALARM: SpO2 di bawah normal!");
            digitalWrite(PIN_BUZZER, HIGH);
            vTaskDelay(pdMS_TO_TICKS(100));
            digitalWrite(PIN_BUZZER, LOW);
        }
        if (notifiedBits & EVT_TEMP_HIGH) {
            Serial.println("[AlarmTask] ALARM: Suhu tubuh abnormal!");
            digitalWrite(PIN_BUZZER, HIGH);
            vTaskDelay(pdMS_TO_TICKS(100));
            digitalWrite(PIN_BUZZER, LOW);
        }
        if (notifiedBits & EVT_HR_LOW) {
            Serial.println("[AlarmTask] ALARM: Detak jantung abnormal!");
            digitalWrite(PIN_BUZZER, HIGH);
            vTaskDelay(pdMS_TO_TICKS(100));
            digitalWrite(PIN_BUZZER, LOW);
        }
        if (notifiedBits & EVT_ALL_CLEAR) {
            if (xSemaphoreTake(xMutexResult, pdMS_TO_TICKS(10)) == pdTRUE) {
                g_result.alarm_emergency = false;
                xSemaphoreGive(xMutexResult);
            }
        }
    }
}

// ─────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────
void setup() {
    // ── Tracealyzer Recorder Initialization ──
    xTraceInitialize();
    xTraceEnable(TRC_START);

    Serial.begin(115200);
    delay(2000);   // Beri waktu USB CDC enumerate di STM32

    Serial.println("\n================================================");
    Serial.println(" VITAL SIGNS MONITOR - FreeRTOS / STM32F411CEU6");
    Serial.println(" Biomedical & Health Monitoring (CLO 3)");
    Serial.println(" Board: WeAct BlackPill V2.0");
    Serial.println("================================================\n");

    // ── GPIO Setup ──
    pinMode(PIN_EMERGENCY_BTN, INPUT_PULLUP);
    pinMode(PIN_BUZZER,        OUTPUT);
    pinMode(PIN_LED_ALARM,     OUTPUT);
    pinMode(PIN_LED_NORMAL,    OUTPUT);

    digitalWrite(PIN_BUZZER,     LOW);
    digitalWrite(PIN_LED_ALARM,  LOW);   // mati (aktif-HIGH eksternal)
    digitalWrite(PIN_LED_NORMAL, HIGH);  // nyala (aktif-HIGH eksternal)

    // ── ADC resolution (STM32F411: default 12-bit, sama dgn ESP32) ──
    analogReadResolution(12);

    // ── RTOS Object Creation ──
    xQueueSensor  = xQueueCreate(10, sizeof(SensorData_t));
    configASSERT(xQueueSensor != NULL);

    xMutexResult  = xSemaphoreCreateMutex();
    configASSERT(xMutexResult != NULL);

    xSemEmergency = xSemaphoreCreateBinary();
    configASSERT(xSemEmergency != NULL);

    // ── Task Creation ──
    // Catatan: hAlarmTask dibuat lebih dulu karena dipakai sebagai target
    // notify dari ISR dan dari vTaskProcessing.
    xTaskCreate(vTaskAlarm,      "AlarmTask", 256, NULL, 5, &hAlarmTask);
    xTaskCreate(vTaskSensorSpO2, "SpO2Task",  256, NULL, 4, &hSpO2Task);
    xTaskCreate(vTaskSensorTemp, "TempTask",  256, NULL, 3, &hTempTask);
    xTaskCreate(vTaskProcessing, "ProcTask",  384, NULL, 3, &hProcTask);
    xTaskCreate(vTaskDisplay,    "DispTask",  512, NULL, 2, &hDispTask);

    // ── Attach ISR — setelah hAlarmTask valid ──
    attachInterrupt(digitalPinToInterrupt(PIN_EMERGENCY_BTN),
                    ISR_EmergencyButton, FALLING);

    Serial.println("[Setup] Semua task berhasil dibuat. Scheduler dimulai.\n");

    vTaskStartScheduler();   // WAJIB dipanggil manual di STM32duino FreeRTOS!
}

// ─────────────────────────────────────────────
//  LOOP — tidak pernah dieksekusi setelah
//  vTaskStartScheduler() dipanggil
// ─────────────────────────────────────────────
void loop() {
    
}