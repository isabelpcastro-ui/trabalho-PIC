# Robô Bombeiro Autônomo & IoT (ESP32-S3 + MQTT)

Firmware desenvolvido para **ESP32-S3** que controla um robô autônomo de combate a incêndios equipado com sensores de chama, tração diferencial, bomba d'água e bico direcionável por servomotor. Possui telemetria e controle remoto em tempo real via **MQTT** (payloads em JSON), além de interface de testes, comandos manuais e simulação via **Monitor Serial**.

> *Adaptado de "Firefighting Robot" (ruturaj1234, Arduino Project Hub, GPL3+).*

---

## Requisitos

### Hardware
* **Microcontrolador:** ESP32-S3 (`ESP32S3 Dev Module`)
* **Sensores:** 3x Sensores de chama infravermelho (Esquerda, Meio, Direita)
* **Atuadores de Tração:** Ponte H (ex: L298N / TB6612FNG) + 2x Motores DC (3–6 V alimentados via PWM em bateria 12 V)
* **Sistema de Combate:** Módulo Relé + Bomba d'água submersível + 1x Micro Servo (ex: SG90/MG90S) para varredura do jato

### Software & Bibliotecas
* **Arduino IDE** ou **PlatformIO** com pacote de placas **`esp32` by Espressif (versão 3.x)**
* **PubSubClient** (by Nick O'Leary)
* **ArduinoJson** (versão 7.x)

---

## Pinagem (ESP32-S3)

> **Nota de Hardware:** O código evita propositalmente GPIOs reservados no ESP32-S3 (`26–32` Flash, `33–37` PSRAM, `19–20` USB, `43–44` Serial e pinos de *strapping* `0, 3, 45, 46`).

| Componente | Pino / Sinal | GPIO (ESP32-S3) | Observação |
| :--- | :--- | :---: | :--- |
| **Sensor Chama (Esquerda)** | `L_SENSOR` | `GPIO 4` | Configurado como `INPUT_PULLDOWN` (Lê `HIGH` na detecção) |
| **Sensor Chama (Meio)** | `M_SENSOR` | `GPIO 5` | Configurado como `INPUT_PULLDOWN` (Lê `HIGH` na detecção) |
| **Sensor Chama (Direita)** | `R_SENSOR` | `GPIO 6` | Configurado como `INPUT_PULLDOWN` (Lê `HIGH` na detecção) |
| **Ponte H (Motor Esq)** | `IN1` / `IN2` | `GPIO 7` / `GPIO 15` | Controle de sentido |
| **Ponte H (Motor Dir)** | `IN3` / `IN4` | `GPIO 16` / `GPIO 17` | Controle de sentido |
| **Ponte H (PWM Esq/Dir)**| `ENA` / `ENB` | `GPIO 18` / `GPIO 8` | Controle de velocidade (`1 kHz`, 8 bits) |
| **Bomba d'Água (Relé)** | `PUMP_PIN` | `GPIO 9` | Inicializado em nível desligado no boot |
| **Servomotor (Bico)** | `SERVO_PIN` | `GPIO 10` | PWM `50 Hz`, 14 bits (cortado após 600 ms parado) |

---
## Esquemático

<img width="1600" height="1064" alt="image" src="https://github.com/user-attachments/assets/dd2021b0-b96d-4275-b928-2cfa80b8ff2f" />

---

## Configurações Principais (`codigo_robo.ino`)

Antes de gravar o código na placa, ajuste as constantes no topo do arquivo:

* **Rede e Broker MQTT:**
  ```cpp
  const char* WIFI_SSID  = "REDE_WIFI_ESCOLHIDA";
  const char* WIFI_PASS  = "SENHA_ESCOLHIDA";
  const char* MQTT_HOST  = "broker.hivemq.com";
  #define TOPIC_BASE       "robobombeiro/seunome" // Altere para um identificador único!
  ```
* **Parâmetros Mecânicos e de Operação:**
  * `USE_SERVO`: `true` usa o servo para varrer o jato (`60°` a `120°`); `false` balança o próprio chassi (*wiggle*).
  * `RELAY_ACTIVE_LOW`: `false` para relés acionados em `HIGH`; `true` para acionamento em `LOW`.
  * `MOTOR_SPEED` (`140`) e `TURN_SPEED` (`170`): Limita o duty cycle do PWM (0–255) para proteger motores de 3–6 V ligados em bateria de 12 V.
  * `INVERTER_FRENTE`: `true` inverte logicamente a frente/traseira e esquerda/direita do chassi.
  * `USAR_SENSORES`: `false` desabilita os pinos físicos para permitir testes exclusivamente via simulação.

---

## Arquitetura e Máquina de Estados (Modo Autônomo)

O firmware opera de forma **100% não bloqueante** (baseado em `millis()`), protegido por um **Watchdog Timer (WDT)** de 10 segundos.

1. **`AUTO_IDLE` (Patrulha / Vigia):** Monitora os 3 sensores com filtro de *debounce* (`50 ms`). Quando parado, dispara alertas de incêndio.
2. **`AUTO_TURNING` (Alinhamento):** Se o fogo for detectado à esquerda (`L` ou `L+M`) ou à direita (`R` ou `M+R`), gira o chassi por `300 ms`.
3. **`AUTO_MOVING` (Aproximação):** Avança em direção ao foco por `500 ms`.
4. **`AUTO_SPRAYING` (Combate):** Para os motores, liga a bomba d'água por `4000 ms` e realiza a varredura horizontal com o servomotor (ou balanço do chassi).
5. **`AUTO_COOLDOWN` (Resfriamento):** Desliga a bomba, centraliza o servo (`90°`) e aguarda `1500 ms` para dissipação de vapor antes de voltar a ler os sensores.

### Camadas de Segurança
* **Parada de Emergência (`emergency_stop`):** Trava motores e bomba imediatamente e bloqueia novos comandos até o envio de `reset_emergency`.
* **Limite da Bomba:** A bomba desliga automaticamente se ficar ligada por mais de `7000 ms` (`PUMP_MAX_ON_MS`), evitando superaquecimento ou operação a seco.
* **Timeout de Movimento Manual:** Em modo manual, qualquer comando de direção para automaticamente após `2000 ms` (`MAX_MOVE_DURATION`) caso a conexão caia.

---

## Interface MQTT

Todos os tópicos derivam de `TOPIC_BASE` (padrão: `robobombeiro/seunome`).

| Tópico | Direção | Retido | Descrição |
| :--- | :---: | :---: | :--- |
| `<BASE>/cmd` | Assina (RX) | Não | Recebe comandos em texto puro (ex: `manual_on`, `f`, `demo_on`). |
| `<BASE>/status` | Publica (TX) | Não | Telemetria completa em JSON enviada a cada `1000 ms` (*heartbeat*). |
| `<BASE>/evento` | Publica (TX) | Não | Confirmações (`ACK`) e alertas assíncronos (`FIRE_ALERT`, `PUMP_ON`). |
| `<BASE>/online` | Publica (TX) | **Sim** | Disponibilidade via *Last Will* (`"1"` = Online, `"0"` = Desconectado). |

### Exemplos de Payloads JSON

**Telemetria (`<BASE>/status`):**
```json
{
  "type": "SENSOR_STATUS",
  "left": 0,
  "middle": 1,
  "right": 0,
  "fire": 1,
  "pump": 1,
  "mode": "auto",
  "emergency": 0,
  "moving": 0,
  "enabled": 1,
  "state": 3,
  "servo": 96,
  "rssi": -62,
  "ts": 45120
}
```
> *Nota: O campo `state` corresponde a: `0` = IDLE, `1` = TURNING, `2` = MOVING, `3` = SPRAYING, `4` = COOLDOWN.*

**Alerta de Chama (`<BASE>/evento`):**
```json
{ "type": "FIRE_ALERT", "sensor": "MIDDLE", "ts": 41005 }
```

---

## Lista de Comandos (MQTT e Monitor Serial)

Os comandos abaixo podem ser enviados tanto no tópico `<BASE>/cmd` quanto pelo **Monitor Serial** (configurado em `115200 baud`, quebra de linha `\n`):

### Controle Geral e Segurança
| Comando | Ação |
| :--- | :--- |
| `robot_on` / `robot_off` | Habilita ou desabilita o funcionamento geral do robô. |
| `manual_on` / `manual_off` | Alterna entre **Modo Manual** e **Modo Autônomo**. |
| `emergency_stop` | **Emergência:** Corta motores e bomba e bloqueia o robô. |
| `reset_emergency` | Desbloqueia o robô após uma parada de emergência. |

### Movimentação e Atuadores *(requer `manual_on`)*
| Comando | Ação |
| :--- | :--- |
| `f` | Move para frente (para sozinho após 2 segundos). |
| `b` | Move para trás (ré). |
| `l` / `r` | Gira sobre o próprio eixo para a esquerda (`l`) ou direita (`r`). |
| `s` | Para os motores imediatamente (funciona em qualquer modo). |
| `pump_on` / `pump_off` | Liga ou desliga a bomba d'água manualmente. |
| `servo:<angulo>` | Posiciona o bico em um ângulo específico (ex: `servo:90`, `servo:120`). |

### Simulação e Demonstração *(requer `manual_off`)*
| Comando | Ação |
| :--- | :--- |
| `fogo_esq` | Simula detecção de chama no sensor esquerdo por `800 ms`. |
| `fogo_meio` | Simula detecção de chama no sensor central por `800 ms`. |
| `fogo_dir` | Simula detecção de chama no sensor direito por `800 ms`. |
| `demo_on` / `demo_off` | Ativa/desativa ciclo automático de demonstração a cada `9 segundos`. |
