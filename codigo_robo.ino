/*
  Robô Bombeiro — ESP32-S3 + MQTT
  Placa: Ferramentas > Placa > esp32 > ESP32S3 Dev Module
  Adaptado de "Firefighting Robot" (ruturaj1234, Arduino Project Hub, GPL3+)

  Requer:
    - Placa ESP32 (pacote "esp32" da Espressif, versão 3.x)
    - Bibliotecas: PubSubClient (Nick O'Leary) e ArduinoJson (v7)
*/
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <esp_task_wdt.h>

// ==================== CONFIGURE AQUI ====================
const char* WIFI_SSID  = "SUA_REDE_WIFI";
const char* WIFI_PASS  = "SUA_SENHA_WIFI";
const char* MQTT_HOST  = "broker.hivemq.com";   // broker público de teste
const uint16_t MQTT_PORT = 1883;
const char* MQTT_USER  = "";                    // vazio se o broker não pede
const char* MQTT_PASSW = "";

// Troque "seunome" por algo só seu: em broker público, qualquer um
// que souber o tópico consegue ler e mandar comandos.
#define TOPIC_BASE   "robobombeiro/seunome"
#define TOPIC_CMD    TOPIC_BASE "/cmd"
#define TOPIC_STATUS TOPIC_BASE "/status"
#define TOPIC_EVENT  TOPIC_BASE "/evento"
#define TOPIC_ONLINE TOPIC_BASE "/online"

#define USE_SERVO        true   // true = servo varre o bico; false = balança o chassi (original)
#define RELAY_ACTIVE_LOW false  // relé com jumper H/L em H: HIGH liga
#define MOTOR_SPEED      140   // 0–255. Bateria 12 V + motores 3–6 V: ~140 (55%)
#define TURN_SPEED       170    // giro precisa de um pouco mais de força
#define INVERTER_FRENTE  true   // true = a antiga traseira passa a ser a frente
#define USAR_SENSORES    true  // false = ignora os sensores reais (só simulação pelo Monitor Serial)
#define SIM_FOGO_MS      800    // quanto tempo a "chama simulada" fica ativa
#define DEMO_INTERVALO_MS 9000  // no modo demo, intervalo entre um fogo simulado e o próximo

// ==================== TEMPOS (iguais ao original) ====================
#define FIRE_DEBOUNCE_MS      50
#define PUMP_MAX_ON_MS        7000
#define SPRAY_DURATION_MS     4000
#define WIGGLE_ON_MS          300
#define WIGGLE_OFF_MS         150
#define MAX_MOVE_DURATION     2000
#define APPROACH_DURATION_MS  500
#define TURN_DURATION_MS      300
#define COOLDOWN_MS           1500
#define HEARTBEAT_INTERVAL    1000
#define WDT_TIMEOUT_MS        10000

// ==================== PINOS (ESP32-S3) ====================
// No ESP32-S3, NAO usar: GPIO 26-32 (memoria flash), 33-37 (PSRAM em placas R8),
// 19-20 (USB), 43-44 (serial), 0, 3, 45, 46 (inicializacao). GPIO 22-25 nao existem.
#define L_SENSOR  4
#define M_SENSOR  5
#define R_SENSOR  6
#define IN1       7
#define IN2       15
#define IN3       16
#define IN4       17
#define ENA       18
#define ENB       8
#define PUMP_PIN  9
#define SERVO_PIN 10

// Servo
#define SERVO_CENTER   90
#define SERVO_MIN      60
#define SERVO_MAX      120
#define SERVO_STEP     2      // graus por passo
#define SERVO_STEP_MS  20     // ms entre passos

// PWM
#define MOTOR_PWM_FREQ 1000
#define MOTOR_PWM_BITS 8
#define SERVO_PWM_FREQ 50
#define SERVO_PWM_BITS 14

// ==================== ESTADO ====================
bool robotEnabled    = true;
bool manualMode      = false;
bool emergencyActive = false;
bool pumpActive      = false;
bool isMoving        = false;
bool wasFireDetected = false;
bool wiggleLeft      = true;

enum WigglePhase { WIGGLE_IDLE, WIGGLE_MOVING, WIGGLE_PAUSING };
WigglePhase wigglePhase        = WIGGLE_IDLE;
unsigned long wigglePhaseStart = 0;

int servoAngle               = SERVO_CENTER;
int servoDir                 = 1;
unsigned long lastServoStep  = 0;
unsigned long lastServoMove  = 0;      // quando o servo recebeu a última posição
bool servoActive             = false;  // true enquanto o sinal está sendo enviado
unsigned long movementStartTime = 0;
unsigned long pumpStartTime     = 0;
unsigned long lastSensorSend    = 0;
unsigned long lastMqttTry       = 0;

int sensorValues[3]               = {0, 0, 0};
unsigned long lastDebounceTime[3] = {0, 0, 0};
int lastStableState[3]            = {0, 0, 0};

// Simulação de chama (para demonstrar sem os sensores)
bool simFire[3]             = {false, false, false};
unsigned long simUntil      = 0;
bool demoMode               = false;
int demoIdx                 = 0;
unsigned long lastDemo      = 0;

enum AutoState { AUTO_IDLE, AUTO_TURNING, AUTO_MOVING, AUTO_SPRAYING, AUTO_COOLDOWN };
AutoState autoState          = AUTO_IDLE;
unsigned long autoStateStart = 0;

char inputBuf[65];
uint8_t inputLen = 0;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// ==================== PUBLICAÇÃO ====================
void publishJson(const char* topic, JsonDocument& doc) {
    char buf[320];
    size_t n = serializeJson(doc, buf, sizeof(buf));
    Serial.println(buf);                       // também aparece no Monitor Serial
    if (mqtt.connected()) mqtt.publish(topic, (const uint8_t*)buf, n, false);
}

void sendAck(const char* cmd, const char* status) {
    JsonDocument doc;
    doc["type"]   = "ACK";
    doc["cmd"]    = cmd;
    doc["status"] = status;
    doc["ts"]     = millis();
    publishJson(TOPIC_EVENT, doc);
}

void sendEvent(const char* type) {
    JsonDocument doc;
    doc["type"] = type;
    doc["ts"]   = millis();
    publishJson(TOPIC_EVENT, doc);
}

void sendFireAlert(const char* sensor) {
    JsonDocument doc;
    doc["type"]   = "FIRE_ALERT";
    doc["sensor"] = sensor;
    doc["ts"]     = millis();
    publishJson(TOPIC_EVENT, doc);
}

void sendSensorData() {
    JsonDocument doc;
    doc["type"]      = "SENSOR_STATUS";
    doc["left"]      = sensorValues[0];
    doc["middle"]    = sensorValues[1];
    doc["right"]     = sensorValues[2];
    doc["fire"]      = (sensorValues[0] || sensorValues[1] || sensorValues[2]) ? 1 : 0;
    doc["pump"]      = pumpActive      ? 1 : 0;
    doc["mode"]      = manualMode      ? "manual" : "auto";
    doc["emergency"] = emergencyActive ? 1 : 0;
    doc["moving"]    = isMoving        ? 1 : 0;
    doc["enabled"]   = robotEnabled    ? 1 : 0;
    doc["state"]     = (int)autoState;
    doc["servo"]     = servoAngle;
    doc["rssi"]      = WiFi.RSSI();
    doc["ts"]        = millis();
    publishJson(TOPIC_STATUS, doc);
}

// ==================== MOTORES ====================
// l / r: 1 = frente, -1 = ré, 0 = parado
void drive(int l, int r, int speed) {
    if (INVERTER_FRENTE) { int t = l; l = -r; r = -t; }   // troca frente/trás e esquerda/direita
    digitalWrite(IN1, l > 0 ? HIGH : LOW);
    digitalWrite(IN2, l < 0 ? HIGH : LOW);
    digitalWrite(IN3, r > 0 ? HIGH : LOW);
    digitalWrite(IN4, r < 0 ? HIGH : LOW);
    ledcWrite(ENA, l != 0 ? speed : 0);
    ledcWrite(ENB, r != 0 ? speed : 0);
}
void _motorsOff() { drive(0, 0, 0); }

void stopMovement() {
    _motorsOff();
    isMoving = false;
}

bool canMove() { return !emergencyActive && robotEnabled; }

void startMove(int l, int r, int speed) {
    if (!canMove()) return;
    _motorsOff();
    drive(l, r, speed);
    isMoving          = true;
    movementStartTime = millis();
}

void forward()    { startMove( 1,  1, MOTOR_SPEED); }
void back()       { startMove(-1, -1, MOTOR_SPEED); }
void driveLeft()  { startMove(-1,  1, TURN_SPEED);  }
void driveRight() { startMove( 1, -1, TURN_SPEED);  }

// Balanço do chassi durante o jato (só quando USE_SERVO = false)
void wiggleMotorLeft()  { if (!canMove()) return; _motorsOff(); drive(1, 0, TURN_SPEED); isMoving = true; }
void wiggleMotorRight() { if (!canMove()) return; _motorsOff(); drive(0, 1, TURN_SPEED); isMoving = true; }

// ==================== SERVO ====================
void servoWrite(int angle) {
    angle = constrain(angle, 0, 180);
    servoAngle = angle;
    if (!USE_SERVO) return;
    uint32_t us   = map(angle, 0, 180, 500, 2400);              // pulso em µs
    uint32_t duty = (uint32_t)((uint64_t)us * ((1 << SERVO_PWM_BITS) - 1) / 20000);   // período de 20 ms
    ledcWrite(SERVO_PIN, duty);
    lastServoMove = millis();
    servoActive   = true;
}

void updateServoSweep() {
    unsigned long now = millis();
    if (now - lastServoStep < SERVO_STEP_MS) return;
    lastServoStep = now;
    int next = servoAngle + servoDir * SERVO_STEP;
    if (next >= SERVO_MAX) { next = SERVO_MAX; servoDir = -1; }
    if (next <= SERVO_MIN) { next = SERVO_MIN; servoDir =  1; }
    servoWrite(next);
}

// ==================== BOMBA ====================
void pumpPin(bool on) {
    digitalWrite(PUMP_PIN, (on == RELAY_ACTIVE_LOW) ? LOW : HIGH);
}

void activatePump() {
    if (!canMove()) return;
    pumpPin(true);
    pumpActive    = true;
    pumpStartTime = millis();
    sendEvent("PUMP_ON");
}

void deactivatePump() {
    pumpPin(false);
    pumpActive  = false;
    wigglePhase = WIGGLE_IDLE;
    stopMovement();
    servoWrite(SERVO_CENTER);
    sendEvent("PUMP_OFF");
}

// ==================== JATO (não bloqueante) ====================
void startSpray() {
    if (!canMove()) return;
    stopMovement();
    activatePump();
    if (USE_SERVO) {
        servoDir      = 1;
        lastServoStep = millis();
    } else {
        wiggleLeft       = true;
        wigglePhase      = WIGGLE_MOVING;
        wigglePhaseStart = millis();
        wiggleMotorLeft();
    }
    autoState      = AUTO_SPRAYING;
    autoStateStart = millis();
}

void updateSpray() {
    unsigned long now = millis();

    if (now - autoStateStart >= SPRAY_DURATION_MS) {
        deactivatePump();
        autoState      = AUTO_COOLDOWN;
        autoStateStart = millis();
        return;
    }

    if (!pumpActive) {
        wigglePhase = WIGGLE_IDLE;
        stopMovement();
        autoState      = AUTO_COOLDOWN;
        autoStateStart = millis();
        return;
    }

    if (USE_SERVO) {
        updateServoSweep();
        return;
    }

    switch (wigglePhase) {
        case WIGGLE_MOVING:
            if (now - wigglePhaseStart >= WIGGLE_ON_MS) {
                stopMovement();
                wigglePhase      = WIGGLE_PAUSING;
                wigglePhaseStart = now;
            }
            break;
        case WIGGLE_PAUSING:
            if (now - wigglePhaseStart >= WIGGLE_OFF_MS) {
                wiggleLeft = !wiggleLeft;
                if (wiggleLeft) wiggleMotorLeft(); else wiggleMotorRight();
                wigglePhase      = WIGGLE_MOVING;
                wigglePhaseStart = now;
            }
            break;
        case WIGGLE_IDLE:
            wiggleLeft = true;
            wiggleMotorLeft();
            wigglePhase      = WIGGLE_MOVING;
            wigglePhaseStart = now;
            break;
    }
}

// ==================== SENSORES ====================
// Saída do sensor vai a LOW quando vê chama.
void readSensors() {
    int raw[3] = {
        (digitalRead(L_SENSOR) == HIGH),
        (digitalRead(M_SENSOR) == HIGH),
        (digitalRead(R_SENSOR) == HIGH)
    };
    unsigned long now = millis();
    for (int i = 0; i < 3; i++) {
        if (raw[i] != lastStableState[i]) {
            lastDebounceTime[i] = now;
            lastStableState[i]  = raw[i];
        }
        if (now - lastDebounceTime[i] >= FIRE_DEBOUNCE_MS) sensorValues[i] = raw[i];
    }
    if (!USAR_SENSORES) {
        for (int i = 0; i < 3; i++) sensorValues[i] = 0;
    }
    // Chama simulada: age como se o sensor tivesse visto fogo
    if (now < simUntil) {
        for (int i = 0; i < 3; i++) if (simFire[i]) sensorValues[i] = 1;
    }
}

// idx: 0 = esquerda, 1 = meio, 2 = direita
void simulateFire(int idx) {
    for (int i = 0; i < 3; i++) simFire[i] = (i == idx);
    simUntil = millis() + SIM_FOGO_MS;
}

// ==================== MODO AUTOMÁTICO ====================
void updateAutoFireFighting() {
    if (!robotEnabled || manualMode || emergencyActive) return;

    switch (autoState) {
        case AUTO_IDLE: {
            bool L = sensorValues[0], M = sensorValues[1], R = sensorValues[2];
            if (!L && !M && !R) break;
            if      (L && M && R) { autoState = AUTO_MOVING;  autoStateStart = millis(); forward();    }
            else if (L && M)      { autoState = AUTO_TURNING; autoStateStart = millis(); driveLeft();  }
            else if (M && R)      { autoState = AUTO_TURNING; autoStateStart = millis(); driveRight(); }
            else if (M)           { autoState = AUTO_MOVING;  autoStateStart = millis(); forward();    }
            else if (L)           { autoState = AUTO_TURNING; autoStateStart = millis(); driveLeft();  }
            else if (R)           { autoState = AUTO_TURNING; autoStateStart = millis(); driveRight(); }
            break;
        }
        case AUTO_TURNING:
            if (millis() - autoStateStart >= TURN_DURATION_MS) {
                stopMovement();
                autoState      = AUTO_MOVING;
                autoStateStart = millis();
                forward();
            }
            break;
        case AUTO_MOVING:
            if (millis() - autoStateStart >= APPROACH_DURATION_MS) {
                stopMovement();
                startSpray();
            }
            break;
        case AUTO_SPRAYING:
            updateSpray();
            break;
        case AUTO_COOLDOWN:
            if (millis() - autoStateStart >= COOLDOWN_MS) autoState = AUTO_IDLE;
            break;
    }
}

// ==================== COMANDOS ====================
void processCommand(const char* cmd) {
    if (strcmp(cmd, "emergency_stop") == 0) {
        emergencyActive = true;
        autoState       = AUTO_IDLE;
        wigglePhase     = WIGGLE_IDLE;
        stopMovement();
        if (pumpActive) deactivatePump();
        sendAck(cmd, "OK");
        return;
    }
    if (strcmp(cmd, "reset_emergency") == 0) {
        emergencyActive = false;
        robotEnabled    = true;
        autoState       = AUTO_IDLE;
        sendAck(cmd, "OK");
        return;
    }
    if (emergencyActive) { sendAck(cmd, "LOCKED"); return; }

    // ---- Simulação de chama ----
    int simIdx = -1;
    if      (strcmp(cmd, "fogo_esq")  == 0) simIdx = 0;
    else if (strcmp(cmd, "fogo_meio") == 0) simIdx = 1;
    else if (strcmp(cmd, "fogo_dir")  == 0) simIdx = 2;
    if (simIdx >= 0) {
        if (manualMode)                 { sendAck(cmd, "DIGITE_manual_off"); return; }
        if (autoState != AUTO_IDLE)     { sendAck(cmd, "OCUPADO");           return; }
        simulateFire(simIdx);
        sendAck(cmd, "OK");
        return;
    }
    if (strcmp(cmd, "demo_on") == 0) {
        manualMode = false;
        demoMode   = true;
        demoIdx    = 0;
        lastDemo   = millis() - DEMO_INTERVALO_MS;   // começa já
        sendAck(cmd, "OK");
        return;
    }
    if (strcmp(cmd, "demo_off") == 0) { demoMode = false; sendAck(cmd, "OK"); return; }

    if      (strcmp(cmd, "robot_on")   == 0) { robotEnabled = true; sendAck(cmd, "OK"); }
    else if (strcmp(cmd, "robot_off")  == 0) { robotEnabled = false; stopMovement(); if (pumpActive) deactivatePump(); sendAck(cmd, "OK"); }
    else if (strcmp(cmd, "manual_on")  == 0) { manualMode = true;  stopMovement(); if (pumpActive) deactivatePump(); autoState = AUTO_IDLE; sendAck(cmd, "OK"); }
    else if (strcmp(cmd, "manual_off") == 0) { manualMode = false; stopMovement(); if (pumpActive) deactivatePump(); autoState = AUTO_IDLE; sendAck(cmd, "OK"); }
    else if (strcmp(cmd, "pump_on")  == 0 && manualMode) { activatePump();   sendAck(cmd, "OK"); }
    else if (strcmp(cmd, "pump_off") == 0 && manualMode) { deactivatePump(); sendAck(cmd, "OK"); }
    else if (strcmp(cmd, "f") == 0 && manualMode) { forward();    sendAck(cmd, "OK"); }
    else if (strcmp(cmd, "b") == 0 && manualMode) { back();       sendAck(cmd, "OK"); }
    else if (strcmp(cmd, "l") == 0 && manualMode) { driveLeft();  sendAck(cmd, "OK"); }
    else if (strcmp(cmd, "r") == 0 && manualMode) { driveRight(); sendAck(cmd, "OK"); }
    else if (strcmp(cmd, "s") == 0)               { stopMovement(); sendAck(cmd, "OK"); }
    else if (strncmp(cmd, "servo:", 6) == 0 && manualMode) {
        servoWrite(atoi(cmd + 6));
        sendAck(cmd, "OK");
    }
    else sendAck(cmd, "IGNORED");   // comando desconhecido ou fora do modo manual
}

// Comandos pelo Monitor Serial (USB), úteis para testar sem Wi-Fi
void readSerialCommands() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n') {
            if (inputLen > 0 && inputBuf[inputLen - 1] == '\r') inputLen--;
            inputBuf[inputLen] = '\0';
            if (inputLen > 0) processCommand(inputBuf);
            inputLen = 0;
        } else if (inputLen < 64) {
            inputBuf[inputLen++] = c;
        } else {
            inputLen = 0;
        }
    }
}

// ==================== MQTT ====================
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
    char cmd[65];
    unsigned int n = length < 64 ? length : 64;
    memcpy(cmd, payload, n);
    cmd[n] = '\0';
    while (n > 0 && (cmd[n - 1] == '\r' || cmd[n - 1] == '\n' || cmd[n - 1] == ' ')) cmd[--n] = '\0';
    if (n > 0) processCommand(cmd);
}

void maintainNetwork() {
    if (WiFi.status() != WL_CONNECTED) return;   // o ESP32 reconecta sozinho
    if (mqtt.connected()) { mqtt.loop(); return; }

    unsigned long now = millis();
    if (now - lastMqttTry < 3000) return;
    lastMqttTry = now;

    char clientId[32];
    snprintf(clientId, sizeof(clientId), "robobombeiro-%06lx", (unsigned long)(ESP.getEfuseMac() & 0xFFFFFF));
    const char* user = strlen(MQTT_USER)  ? MQTT_USER  : nullptr;
    const char* pass = strlen(MQTT_PASSW) ? MQTT_PASSW : nullptr;

    // Last Will: se o robô cair, o broker publica "0" em /online
    if (mqtt.connect(clientId, user, pass, TOPIC_ONLINE, 1, true, "0")) {
        mqtt.publish(TOPIC_ONLINE, "1", true);
        mqtt.subscribe(TOPIC_CMD);
        sendEvent("CONNECTED");
    } else {
        Serial.printf("MQTT falhou, estado %d\n", mqtt.state());
    }
}

// ==================== WATCHDOG ====================
void setupWatchdog() {
    esp_task_wdt_config_t cfg = {};
    cfg.timeout_ms     = WDT_TIMEOUT_MS;
    cfg.idle_core_mask = 0;
    cfg.trigger_panic  = true;
    if (esp_task_wdt_init(&cfg) != ESP_OK) esp_task_wdt_reconfigure(&cfg);
    esp_task_wdt_add(NULL);
}

// ==================== SETUP / LOOP ====================
void setup() {
    Serial.begin(115200);

  #if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
      Serial.setTxTimeoutMs(0);   // não trava o código quando não há computador conectado
  #endif




    pumpPin(false);                 // define o nível antes de virar saída: bomba não pulsa no boot
    pinMode(PUMP_PIN, OUTPUT);
    pumpPin(false);

    pinMode(L_SENSOR, INPUT_PULLDOWN);
    pinMode(M_SENSOR, INPUT_PULLDOWN);
    pinMode(R_SENSOR, INPUT_PULLDOWN);

    pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
    ledcAttach(ENA, MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
    ledcAttach(ENB, MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
    stopMovement();

    if (USE_SERVO) ledcAttach(SERVO_PIN, SERVO_PWM_FREQ, SERVO_PWM_BITS);
    servoWrite(SERVO_CENTER);

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);

    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setCallback(onMqttMessage);
    mqtt.setBufferSize(512);
    mqtt.setSocketTimeout(3);       // evita travar o loop se o broker não responder

    setupWatchdog();
}

void loop() {
    esp_task_wdt_reset();

    maintainNetwork();
    readSerialCommands();

    // Tempo máximo de movimento manual
    if (isMoving && !pumpActive && (manualMode || autoState == AUTO_IDLE)) {
        if (millis() - movementStartTime >= MAX_MOVE_DURATION) stopMovement();
    }

    // Segurança: bomba nunca fica ligada mais que PUMP_MAX_ON_MS
    if (pumpActive && (millis() - pumpStartTime >= PUMP_MAX_ON_MS)) {
        deactivatePump();
        autoState      = manualMode ? AUTO_IDLE : AUTO_COOLDOWN;
        autoStateStart = millis();
    }

    // Modo demo: simula fogo em esquerda, meio e direita, um de cada vez
    if (demoMode && !manualMode && autoState == AUTO_IDLE && millis() - lastDemo >= DEMO_INTERVALO_MS) {
        simulateFire(demoIdx);
        demoIdx  = (demoIdx + 1) % 3;
        lastDemo = millis();
    }

    readSensors();

    // Só avisa sobre fogo com o robô parado: água e vapor atrapalham o sensor
    if (autoState == AUTO_IDLE) {
        bool fireNow = (sensorValues[0] || sensorValues[1] || sensorValues[2]);
        if (fireNow && !wasFireDetected) {
            wasFireDetected = true;
            if      (sensorValues[0]) sendFireAlert("LEFT");
            else if (sensorValues[1]) sendFireAlert("MIDDLE");
            else                      sendFireAlert("RIGHT");
        } else if (!fireNow && wasFireDetected) {
            wasFireDetected = false;
            sendEvent("FIRE_CLEARED");
        }
    }

    updateAutoFireFighting();

    // Servo parado: corta o sinal depois de 0,6 s para ele não ficar tremendo
    if (USE_SERVO && servoActive && autoState != AUTO_SPRAYING && millis() - lastServoMove > 600) {
        ledcWrite(SERVO_PIN, 0);
        servoActive = false;
    }
    if (millis() - lastSensorSend >= HEARTBEAT_INTERVAL) {
        sendSensorData();
        lastSensorSend = millis();
    }
}
