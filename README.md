# Zipline AeroPod Shield

## ¿Qué es?

Es un prototipo IoT que vigila la cabina de carga de un dron de Zipline, el cual transporta insumos médicos sensibles como plasma, vacunas y antídotos. El dispositivo mide temperatura, humedad y gas, y avisa cuando la carga está en riesgo.

Está construido sobre un **ESP32**, simulado en **Wokwi**, programado en **C++ (Arduino)** con el framework **ModestIoT**.

## Componentes

| Componente | Función | Pin del ESP32 |
|---|---|---|
| DHT22 | Mide temperatura y humedad | GPIO 27 |
| Sensor de gas MQ-2 | Detecta gas inflamable (curva LPG) | GPIO 34 (analógico) |
| LCD 16x2 I2C (`0x27`) | Muestra lecturas y estado | SDA 21, SCL 22 |
| Buzzer | Alarma sonora | GPIO 25 |
| LED rojo con resistencia de 1 kΩ | Alarma visual | GPIO 14 |

La salida digital del sensor de gas está cableada al GPIO 35, pero el programa no la usa.

## Estados de operación

| Estado | Condición | LCD | LED | Buzzer |
|---|---|---|---|---|
| **NORMAL** | Temperatura < 6 °C y gas ≤ 200 ppm | Lecturas y `AEROPOD: SECURE` | Apagado | Apagado |
| **WARNING** | Temperatura de 6 °C a menos de 12 °C y gas ≤ 200 ppm | Lecturas y `COLD CHAIN WARN` | Parpadea cada 1 s | Un pitido corto al entrar |
| **DAMAGE** | Temperatura ≥ 12 °C o gas > 200 ppm | Lecturas y `DAMAGE!` parpadeando | Encendido fijo | Pitidos repetidos a 2500 Hz |

```mermaid
stateDiagram-v2
    [*] --> NORMAL
    NORMAL --> WARNING: temperatura >= 6 °C
    WARNING --> NORMAL: temperatura < 6 °C
    NORMAL --> DAMAGE: temperatura >= 12 °C o gas > 200 ppm
    WARNING --> DAMAGE: temperatura >= 12 °C o gas > 200 ppm
```

### Bloqueo en DAMAGE (latching)

Una vez que entra en **DAMAGE**, el dispositivo no vuelve a NORMAL ni a WARNING, aunque los valores bajen. Solo sale con un reinicio o cortando la energía. Así se conserva la evidencia de que la carga pudo dañarse.

## Funcionamiento

1. **Arranque:** inicia el puerto serie, el bus I2C, el LCD y los sensores. El sensor de gas se calibra durante 30 segundos en aire limpio.
2. **Muestreo:** los sensores entregan lecturas cada 2 segundos.
3. **Evaluación:** con cada lectura se decide el estado, con prioridad DAMAGE > WARNING > NORMAL.
4. **Actuación:** si el estado cambia, se actualizan el LCD, el LED y el buzzer, y se registra el cambio en consola.
5. **Parpadeos:** dos temporizadores (500 ms y 1000 ms) controlan las alarmas sin bloquear el programa.

## Diseño del código

- **`AeroPodDevice`** hereda de `Device` y reúne los sensores, los actuadores y la lógica de estados.
- **Orientado a eventos:** el método `on()` recibe las lecturas y los avisos de los temporizadores. El `loop()` no tiene lógica.
- **`OperationState`** es una enumeración con los tres estados.
- **Constantes** para pines, umbrales, tiempos y mensajes.

## Cómo probarlo en Wokwi

1. Inicia la simulación y espera los 30 segundos de calibración con el gas en un valor bajo.
2. Pon el DHT22 por debajo de 6 °C: estado NORMAL.
3. Súbelo a un valor entre 6 y 11.9 °C: estado WARNING.
4. Súbelo a 12 °C o más, o aumenta el gas por encima de 200 ppm: estado DAMAGE.
5. Baja los valores y comprueba que sigue en DAMAGE.
