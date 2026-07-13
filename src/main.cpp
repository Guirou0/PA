// ============================================================
//  PA_Moto_2026 — Firmware ESP32 DOIT DevKit V1
//  main.cpp
//
//  UARTs:
//    UART0 (pinos 0/1)   → Daly BMS 27S
//    UART1 (D12=RX,D14=TX) → Nextion NX8048T050 (remapeado)
//    TWAI  (D16=RX,D17=TX) → Sevcon Gen4 via SN65HVD230 U3
//    BT Classic (rádio interno) → Debug sem display (sem UART extra)
//
//  Mapeamento CAN confirmado por análise real do IXXAT log + DVT:
//
//   0x0080  SYNC CANopen              — ignorar
//   0x0701  NMT Heartbeat             — byte[0]=0x05 = Sevcon operacional
//   0x0159  bytes[0:2] s16 LE → Iq (corrente torque, unid. internas)
//           bytes[2:4] s16 LE → Id (corrente flux, unid. internas)
//           bytes[4:6] s16 LE → corrente fase A
//           bytes[6:8] s16 LE → corrente fase B
//   0x0254  bytes[0:2] s16 LE → corrente motor × 0.0625 = A
//           bytes[2:4] u16 LE → corrente RMS × 0.0625 = A
//           bytes[4:6] u16 LE → slip / potência (valor pequeno)
//           bytes[6:8] u16 LE → FIXO 1258 = ref. interna Sevcon
//   0x0201  bytes[0:2] u16 LE → TENSÃO BUS DC × 0.0625 = V
//           bytes[4:6] u16 LE → TEMP HEATSINK ÷ 10 = °C  (fixo 349→34.9°C no banco)
//   0x0359  bytes[0:2] u16 LE → TENSÃO PACK × 0.0625 = V  (113–114V = 27S ✓)
//           byte[2]    u8     → TEMP MOTOR °C direto        (23–24°C no banco ✓)
//           byte[3]    u8     → flags/status
//   0x0441  bytes[0:2] u16 LE → FIXO 8000 (limite RPM config DVT)
//           bytes[4:8] s32 LE → posição encoder acumulada
//                               RPM = |Δpos| / Δt_s / PPR × 60
//                               PPR=16 confirmado: 136 u/s ÷ 16 × 60 ≈ 510 RPM (limite DVT)
//
//  Display Nextion (mapeado do Display1.ino original):
//    t1  (pg0, id 2)  → batCharge   = SOC %
//    t3  (pg0, id 4)  → batTension  = tensão pack V
//    t5  (pg0, id 6)  → batTemp     = temperatura pack °C
//    t7  (pg0, id 8)  → motorTemp   = temperatura motor °C
//    t9  (pg0, id 10) → motorRpm    = RPM
//    t11 (pg0, id 12) → brakeCharge = corrente regenerativa A
//    j0  (pg0, id 13) → brakeProgress = SOC % (barra)
//    t12 (pg0, id 14) → speed       = velocidade km/h
// ============================================================

#include <Arduino.h>
#include "driver/twai.h"
#include "EasyNextionLibrary.h"
#include <daly-bms-uart.h>
#include "BluetoothSerial.h"

// ============================================================
//  PINAGEM
// ============================================================
#define NEXTION_RX     12    // D12 → RX ESP32 (TX Nextion)
#define NEXTION_TX     14    // D14 → TX ESP32 (RX Nextion)
#define CAN_RX_PIN     16    // RX2 → SN65HVD230 U3 (Sevcon)
#define CAN_TX_PIN     17    // TX2 → SN65HVD230 U3 (Sevcon)
// UART0 pinos 0/1 → Daly BMS (padrão do DevKit, sem redefinição)

#define SHUTDOWN_PIN   15    // D15 → K1/K2 via ULN2003A

// Fans via ULN2003A IC1 (D25–D27, D32, D23, D33)
#define FAN1_PIN       25
#define FAN2_PIN       26
#define FAN3_PIN       27
#define FAN4_PIN       32
#define FAN5_PIN       23
#define FAN6_PIN       33

// ============================================================
//  CONSTANTES DE CONVERSÃO CAN (confirmadas numericamente)
// ============================================================
// IDs dos TPDOs
#define CAN_ID_SYNC    0x0080
#define CAN_ID_NMT     0x0701
#define CAN_ID_TPDO1   0x0159   // Iq, Id, correntes de fase
#define CAN_ID_TPDO2   0x0254   // corrente motor, RMS
#define CAN_ID_TPDO3   0x0201   // tensão bus DC, temp heatsink
#define CAN_ID_TPDO4   0x0359   // tensão pack, temp motor
#define CAN_ID_TPDO5   0x0441   // encoder posição → RPM

// Escalas confirmadas por análise quantitativa dos dados reais
#define SCALE_VOLTAGE   0.0625f  // u16 raw → Volts (ambas as tensões)
#define SCALE_CURRENT   0.0625f  // s16 raw → Amperes
#define SCALE_HEATSINK  10.0f    // u16 raw ÷ 10 → °C

// Encoder: PPR=16 confirmado (136 u/s ÷ 16 × 60 = 510 RPM = limite configurado no DVT)
#define ENCODER_PPR     16

// NMT
#define NMT_OPERATIONAL 0x05

// ============================================================
//  PARÂMETROS DA MOTO (ajustar conforme especificação real)
// ============================================================
#define GEAR_RATIO            4.5f    // relação de transmissão total (motor → roda)
#define WHEEL_CIRCUMFERENCE_M 1.9f    // metros (roda ~600mm)
#define TEMP_FAN_ON           40.0f   // °C: liga fans
#define TEMP_FAN_OFF          35.0f   // °C: desliga fans (histerese)
#define SOC_SHUTDOWN_MIN      5.0f    // %: dispara shutdown por SOC crítico
#define VOLTAGE_SHUTDOWN_MIN  89.1f   // V: 27S × 3.3V (tensão mínima)
#define NMT_TIMEOUT_MS        2000    // ms sem heartbeat → Sevcon offline

// ============================================================
//  PERIFÉRICOS GLOBAIS
// ============================================================
EasyNex        myNex(Serial1);   // Nextion em UART1 remapeado
Daly_BMS_UART  daly(Serial);     // Daly BMS em UART0
BluetoothSerial BT;               // Debug wireless (rádio interno, sem UART)

// ============================================================
//  ESTRUTURA DE DADOS COMPARTILHADOS
// ============================================================
typedef struct {
    // — Sevcon Gen4 (CAN) —
    float    bus_voltage;       // V   — 0x0201 bytes[0:2] × 0.0625
    float    pack_voltage_can;  // V   — 0x0359 bytes[0:2] × 0.0625
    float    temp_motor;        // °C  — 0x0359 byte[2] direto
    float    temp_heatsink;     // °C  — 0x0201 bytes[4:6] ÷ 10
    float    current_motor;     // A   — 0x0254 bytes[0:2] × 0.0625 (signed)
    float    current_rms;       // A   — 0x0254 bytes[2:4] × 0.0625
    int16_t  iq;                // u.i.— 0x0159 bytes[0:2] (corrente torque)
    float    rpm;               // RPM — calculado via delta encoder 0x0441
    float    speed_kmh;         // km/h
    bool     sevcon_online;

    // — Daly BMS 27S (UART) —
    float    pack_voltage;      // V
    float    pack_current;      // A  (negativo = descarga)
    float    soc;               // %
    float    temp_pack;         // °C
    bool     bms_online;

    // — Calculados —
    float    regen_current;     // A  (> 0 apenas quando carregando)
    bool     fans_on;
    bool     shutdown_active;
} VehicleData_t;

static VehicleData_t     gData  = {};
static SemaphoreHandle_t gMutex = NULL;

// Acesso seguro ao gData
#define LOCK()   xSemaphoreTake(gMutex, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(gMutex)

// ============================================================
//  PROTÓTIPOS
// ============================================================
void initTWAI();
void parseSevconCAN(const twai_message_t &msg);
void atualizaDisplay(const VehicleData_t &d);
void btPrintStatus(const VehicleData_t &d);

void taskCAN(void *pv);
void taskBMS(void *pv);
void taskDisplay(void *pv);
void taskControle(void *pv);
void taskBluetooth(void *pv);

// ============================================================
//  SETUP — hardware sempre antes das tasks
// ============================================================
void setup() {
    // Mutex
    gMutex = xSemaphoreCreateMutex();
    configASSERT(gMutex);

    // UART0: Daly BMS 27S (pinos 0/1, padrão DevKit)
    Serial.begin(9600);
    daly.Init();

    // UART1: Nextion NX8048T050 (D12=RX, D14=TX, remapeado)
    // myNex.begin() primeiro, depois Serial1.begin() sobrescreve os pinos
    myNex.begin(9600);
    Serial1.begin(9600, SERIAL_8N1, NEXTION_RX, NEXTION_TX);

    // TWAI: Sevcon Gen4 via SN65HVD230 U3
    initTWAI();

    // Bluetooth Classic: nome visível no pareamento
    // Usa o rádio Wi-Fi/BT interno do ESP32 — não ocupa nenhuma UART
    BT.begin("PA_Moto_2026");

    // GPIOs de controle
    pinMode(SHUTDOWN_PIN, OUTPUT);
    digitalWrite(SHUTDOWN_PIN, LOW);

    for (uint8_t pin : {FAN1_PIN, FAN2_PIN, FAN3_PIN, FAN4_PIN, FAN5_PIN, FAN6_PIN}) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }

    // Tasks — sempre por último (hardware já pronto)
    // Core 0: leitura de dados (tempo-crítico)
    xTaskCreatePinnedToCore(taskCAN,       "CAN",     4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(taskBMS,       "BMS",     4096, NULL, 2, NULL, 0);
    // Core 1: saídas
    xTaskCreatePinnedToCore(taskDisplay,   "Display", 4096, NULL, 1, NULL, 1);
    xTaskCreatePinnedToCore(taskControle,  "Ctrl",    2048, NULL, 1, NULL, 1);
    xTaskCreatePinnedToCore(taskBluetooth, "BT",      4096, NULL, 1, NULL, 1);
}

void loop() {
    vTaskDelete(NULL);  // loop() não usado; libera stack
}

// ============================================================
//  TWAI — inicialização
// ============================================================
void initTWAI() {
    twai_general_config_t g = {
        .mode           = TWAI_MODE_NORMAL,
        .tx_io          = (gpio_num_t)CAN_TX_PIN,
        .rx_io          = (gpio_num_t)CAN_RX_PIN,
        .clkout_io      = TWAI_IO_UNUSED,
        .bus_off_io     = TWAI_IO_UNUSED,
        .tx_queue_len   = 5,
        .rx_queue_len   = 20,
        .alerts_enabled = TWAI_ALERT_BUS_ERROR | TWAI_ALERT_BUS_OFF,
        .clkout_divider = 0,
    };
    twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    ESP_ERROR_CHECK(twai_driver_install(&g, &t, &f));
    ESP_ERROR_CHECK(twai_start());
}

// ============================================================
//  PARSER CAN — Sevcon Gen4
//  Todos os valores confirmados numericamente com dados reais
// ============================================================
void parseSevconCAN(const twai_message_t &msg) {

    // Estado persistente do encoder para cálculo de RPM
    static int32_t  enc_last   = 0;
    static uint32_t enc_t_last = 0;
    static bool     enc_init   = false;

    switch (msg.identifier) {

        // ---- 0x0159: Iq, Id, correntes de fase -------------------------
        case CAN_ID_TPDO1: {
            int16_t iq = (int16_t)( (uint16_t)(msg.data[1] << 8) | msg.data[0] );
            LOCK();
            gData.iq = iq;
            UNLOCK();
            break;
        }

        // ---- 0x0254: corrente motor + RMS ------------------------------
        case CAN_ID_TPDO2: {
            int16_t  i_mot = (int16_t)( (uint16_t)(msg.data[1] << 8) | msg.data[0] );
            uint16_t i_rms = (uint16_t)(msg.data[3] << 8) | msg.data[2];
            LOCK();
            gData.current_motor = i_mot * SCALE_CURRENT;
            gData.current_rms   = i_rms * SCALE_CURRENT;
            UNLOCK();
            break;
        }

        // ---- 0x0201: tensão bus DC + temperatura heatsink --------------
        case CAN_ID_TPDO3: {
            uint16_t v_bus  = (uint16_t)(msg.data[1] << 8) | msg.data[0];
            uint16_t t_hs   = (uint16_t)(msg.data[5] << 8) | msg.data[4];
            LOCK();
            gData.bus_voltage   = v_bus * SCALE_VOLTAGE;
            gData.temp_heatsink = t_hs  / SCALE_HEATSINK;
            UNLOCK();
            break;
        }

        // ---- 0x0359: tensão pack + temperatura motor -------------------
        case CAN_ID_TPDO4: {
            uint16_t v_pack = (uint16_t)(msg.data[1] << 8) | msg.data[0];
            uint8_t  t_mot  = msg.data[2];  // °C direto, confirmado 23-24°C no banco
            LOCK();
            gData.pack_voltage_can = v_pack * SCALE_VOLTAGE;
            gData.temp_motor       = (float)t_mot;
            UNLOCK();
            break;
        }

        // ---- 0x0441: posição encoder → RPM ----------------------------
        // PPR=16 confirmado: 136 u/s ÷ 16 × 60 = 510 RPM ≈ limite do DVT (0x1F40÷16=500 RPM)
        case CAN_ID_TPDO5: {
            int32_t enc_pos = (int32_t)(
                ((uint32_t)msg.data[7] << 24) |
                ((uint32_t)msg.data[6] << 16) |
                ((uint32_t)msg.data[5] <<  8) |
                 (uint32_t)msg.data[4]
            );
            uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

            if (enc_init) {
                int32_t  delta = enc_pos - enc_last;
                uint32_t dt_ms = now_ms  - enc_t_last;

                if (dt_ms > 0 && dt_ms < 500) {   // ignora gaps grandes (startup)
                    float dt_s   = dt_ms / 1000.0f;
                    float rpm    = ((float)abs(delta) / dt_s / ENCODER_PPR) * 60.0f;
                    // Sinal do delta indica direção; abs() = velocidade escalar
                    float speed  = (rpm / GEAR_RATIO) * WHEEL_CIRCUMFERENCE_M * 60.0f / 1000.0f;
                    LOCK();
                    gData.rpm       = rpm;
                    gData.speed_kmh = speed;
                    UNLOCK();
                }
            }
            enc_last   = enc_pos;
            enc_t_last = now_ms;
            enc_init   = true;
            break;
        }

        // ---- 0x0701: NMT Heartbeat ------------------------------------
        case CAN_ID_NMT: {
            if (msg.data[0] == NMT_OPERATIONAL) {
                LOCK();
                gData.sevcon_online = true;
                UNLOCK();
            }
            break;
        }

        // ---- 0x0080: SYNC — ignorado ----------------------------------
        case CAN_ID_SYNC:
        default:
            break;
    }
}

// ============================================================
//  TASK 1 — Leitura CAN Sevcon (Core 0, prioridade 3)
// ============================================================
void taskCAN(void *pv) {
    twai_message_t msg;
    uint32_t       alerts;
    uint32_t       last_nmt_ms = 0;

    while (1) {
        // Verifica alertas do barramento
        if (twai_read_alerts(&alerts, 0) == ESP_OK) {
            if (alerts & TWAI_ALERT_BUS_OFF) {
                // Bus-off: recovery automático
                twai_stop();
                twai_initiate_recovery();
                twai_start();
            }
        }

        if (twai_receive(&msg, pdMS_TO_TICKS(10)) == ESP_OK) {
            // Atualiza timer do watchdog NMT
            if (msg.identifier == CAN_ID_NMT) {
                last_nmt_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
            }
            parseSevconCAN(msg);
        }

        // Watchdog NMT: sem heartbeat por NMT_TIMEOUT_MS → offline
        uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        if (last_nmt_ms > 0 && (now - last_nmt_ms) > NMT_TIMEOUT_MS) {
            LOCK();
            gData.sevcon_online = false;
            gData.rpm           = 0.0f;
            gData.speed_kmh     = 0.0f;
            UNLOCK();
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ============================================================
//  TASK 2 — Leitura BMS Daly 27S (Core 0, prioridade 2)
// ============================================================
void taskBMS(void *pv) {
    while (1) {
        bool ok = daly.update();

        if (ok) {
            float current = daly.get.packCurrent;
            LOCK();
            gData.pack_voltage  = daly.get.packVoltage;
            gData.pack_current  = current;
            gData.soc           = daly.get.packSOC;
            gData.temp_pack     = (float)daly.get.tempAverage;
            // Corrente positiva no Daly = carga (regeneração)
            gData.regen_current = (current > 0.0f) ? current : 0.0f;
            gData.bms_online    = true;
            UNLOCK();
        } else {
            LOCK();
            gData.bms_online = false;
            UNLOCK();
        }

        vTaskDelay(pdMS_TO_TICKS(1000));   // Daly: poll a 1 Hz
    }
}

// ============================================================
//  ATUALIZAÇÃO DO DISPLAY NEXTION
//  Componentes mapeados exatamente do Display1.ino original
// ============================================================
void atualizaDisplay(const VehicleData_t &d) {
    char buf[40];

    // t1 — batCharge: SOC %
    snprintf(buf, sizeof(buf), "t1.txt=\"%.0f%%\"", d.soc);
    myNex.writeStr(buf);

    // t3 — batTension: tensão pack V
    // Usa Daly como primária (mais preciso), fallback para CAN se BMS offline
    float v_pack = d.bms_online ? d.pack_voltage : d.pack_voltage_can;
    snprintf(buf, sizeof(buf), "t3.txt=\"%.1fV\"", v_pack);
    myNex.writeStr(buf);

    // t5 — batTemp: temperatura pack °C (Daly)
    snprintf(buf, sizeof(buf), "t5.txt=\"%.0f°C\"", d.temp_pack);
    myNex.writeStr(buf);

    // t7 — motorTemp: temperatura motor °C (Sevcon 0x0359 byte[2])
    snprintf(buf, sizeof(buf), "t7.txt=\"%.0f°C\"", d.temp_motor);
    myNex.writeStr(buf);

    // t9 — motorRpm: RPM calculado via encoder
    snprintf(buf, sizeof(buf), "t9.txt=\"%.0f\"", d.rpm);
    myNex.writeStr(buf);

    // t11 — brakeCharge: corrente de regeneração A
    snprintf(buf, sizeof(buf), "t11.txt=\"%.1fA\"", d.regen_current);
    myNex.writeStr(buf);

    // j0 — brakeProgress: barra de SOC (0–100)
    snprintf(buf, sizeof(buf), "j0.val=%d", constrain((int)d.soc, 0, 100));
    myNex.writeStr(buf);

    // t12 — speed: velocidade km/h
    snprintf(buf, sizeof(buf), "t12.txt=\"%.0f\"", d.speed_kmh);
    myNex.writeStr(buf);
}

// ============================================================
//  TASK 3 — Display Nextion (Core 1, prioridade 1)
// ============================================================
void taskDisplay(void *pv) {
    VehicleData_t local;

    while (1) {
        // Copia para local antes de chamar Serial (evita segurar mutex em I/O)
        LOCK();
        local = gData;
        UNLOCK();

        atualizaDisplay(local);
        myNex.NextionListen();   // captura eventos de toque

        vTaskDelay(pdMS_TO_TICKS(100));   // 10 Hz
    }
}

// ============================================================
//  TASK 4 — Controle Fans + Shutdown (Core 1, prioridade 1)
// ============================================================
void taskControle(void *pv) {
    bool fans_on = false;

    while (1) {
        float temp_m, temp_hs, soc, v_pack;
        LOCK();
        temp_m  = gData.temp_motor;
        temp_hs = gData.temp_heatsink;
        soc     = gData.soc;
        v_pack  = gData.pack_voltage;
        UNLOCK();

        // Usa a maior temperatura entre motor e heatsink para as fans
        float temp_ref = max(temp_m, temp_hs);

        // Histerese de temperatura
        if (!fans_on && temp_ref >= TEMP_FAN_ON)  fans_on = true;
        if ( fans_on && temp_ref <= TEMP_FAN_OFF) fans_on = false;

        uint8_t fan_state = fans_on ? HIGH : LOW;
        digitalWrite(FAN1_PIN, fan_state);
        digitalWrite(FAN2_PIN, fan_state);
        digitalWrite(FAN3_PIN, fan_state);
        digitalWrite(FAN4_PIN, fan_state);
        digitalWrite(FAN5_PIN, fan_state);
        digitalWrite(FAN6_PIN, fan_state);

        // Shutdown: SOC crítico OU tensão abaixo do mínimo de segurança
        // Só dispara se BMS estiver online para evitar falso shutdown
        bool shutdown = false;
        LOCK();
        if (gData.bms_online) {
            shutdown = (soc    > 0.0f && soc    < SOC_SHUTDOWN_MIN) ||
                       (v_pack > 0.0f && v_pack < VOLTAGE_SHUTDOWN_MIN);
        }
        UNLOCK();

        digitalWrite(SHUTDOWN_PIN, shutdown ? HIGH : LOW);

        LOCK();
        gData.fans_on        = fans_on;
        gData.shutdown_active = shutdown;
        UNLOCK();

        vTaskDelay(pdMS_TO_TICKS(500));   // 2 Hz
    }
}

// ============================================================
//  BLUETOOTH — output de debug
//  Conecte com qualquer app de Serial Bluetooth (ex: "Serial
//  Bluetooth Terminal" no Android) ao dispositivo "PA_Moto_2026"
// ============================================================
void btPrintStatus(const VehicleData_t &d) {
    char buf[300];
    snprintf(buf, sizeof(buf),
        "=== PA_Moto_2026 ===\r\n"
        "Velocidade : %5.1f km/h   RPM: %6.0f\r\n"
        "Tensao Pack: %6.2f V     Bus DC: %6.2f V\r\n"
        "SOC        : %5.1f %%    Corrente: %+6.2f A\r\n"
        "Temp Motor : %5.1f C     Heatsink: %5.1f C\r\n"
        "Temp Pack  : %5.1f C     Regen:    %5.2f A\r\n"
        "Corr Motor : %+5.2f A    RMS:      %5.2f A\r\n"
        "Fans: %-3s  Shutdown: %-5s  Sevcon: %-7s  BMS: %s\r\n"
        "====================\r\n",
        d.speed_kmh, d.rpm,
        d.pack_voltage,   d.bus_voltage,
        d.soc,            d.pack_current,
        d.temp_motor,     d.temp_heatsink,
        d.temp_pack,      d.regen_current,
        d.current_motor,  d.current_rms,
        d.fans_on         ? "ON"     : "OFF",
        d.shutdown_active ? "ATIVO"  : "ok",
        d.sevcon_online   ? "online" : "OFFLINE",
        d.bms_online      ? "online" : "OFFLINE"
    );
    BT.print(buf);
}

// ============================================================
//  TASK 5 — Bluetooth debug (Core 1, prioridade 1)
// ============================================================
void taskBluetooth(void *pv) {
    VehicleData_t local;

    while (1) {
        if (BT.hasClient()) {
            LOCK();
            local = gData;
            UNLOCK();

            btPrintStatus(local);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));   // 1 Hz — suficiente para debug
    }
}