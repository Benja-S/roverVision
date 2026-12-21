# roverVision

Rover de tracción diferencial basado en un ESP8266, controlado desde un PC. Un teléfono Android montado en el vehículo entrega video y orientación (giroscopio). El PC detecta el piso en la imagen, estima la distancia a los obstáculos, dibuja un mapa aproximado y permite conducir en modo manual o automático desde una página web.

Proyecto de la carrera de Ingeniería Electrónica, INACAP.

## Cómo funciona

```mermaid
flowchart LR
    TEL[Teléfono<br>IP Webcam] -->|video y giroscopio| PC
    ESP[ESP8266] -->|sonar, ToF, voltaje, corriente| PC
    PC[PC<br>visión, mapa, conducta, interfaz] -->|órdenes y heartbeat| ESP
    ESP --> L298N --> M[2 motores DC]
    ESP --> S[Servo + VL53L0X]
```

1. **Video.** El teléfono transmite con la app IP Webcam. El PC lee los cuadros y los datos de los sensores del teléfono.
2. **Detección de piso.** El modelo preentrenado SegFormer-B0 (ADE20K) marca qué píxeles son piso o alfombra. No se entrenó un modelo propio.
3. **Distancia.** Conociendo la altura, la inclinación y el campo visual de la cámara, y suponiendo un piso plano, la fila de la imagen donde termina el piso se convierte en centímetros. El resultado es un conjunto de "rayos", similar a un lidar virtual.
4. **Mapa.** No hay encoders. La posición se estima a partir de las órdenes de movimiento, una velocidad calibrada y el rumbo del giroscopio. Los obstáculos vienen de la cámara y del sonar.
5. **Modo automático.** Avanza en pulsos cortos si el camino está libre, gira hacia la zona más abierta si no lo está, busca los bordes del área ya mapeada e intenta liberarse si detecta que quedó atascado.
6. **Interfaz.** Una página local muestra el video con el piso resaltado, el mapa, los sensores y los controles.

Los módulos del PC se comunican solo a través de un bus interno de publicación y suscripción (`rover/bus.py`); los tipos de mensajes están en `rover/contracts.py`.

### Comunicación

- **LAN directa** (por defecto): el PC se conecta al puerto 4210 de la placa con una clave. Es rápida (mediana medida de 6 ms), pero **no está cifrada**: usar solo en redes de confianza.
- **Nube** (`--cloud`): MQTT sobre TLS mediante HiveMQ Cloud. Tiene más retardo.

### Seguridad

- Si la placa deja de recibir el *heartbeat* del PC, detiene los motores (watchdog).
- La parada de emergencia queda enclavada hasta presionar **Clear**.
- Cada pulso de movimiento dura como máximo 2000 ms.
- La placa bloquea el avance si el sonar detecta un obstáculo cercano; el PC además considera el sensor ToF.
- "Sin eco" se interpreta como camino libre, por lo que ningún sensor es suficiente por sí solo.

## Hardware

- NodeMCU v2 (ESP8266)
- Driver L298N (con los jumpers ENA/ENB puestos)
- 2 motorreductores DC y una rueda loca
- Servo SG90 con sensor de distancia láser VL53L0X
- Sensor ultrasónico HC-SR04 (con divisor resistivo en ECHO)
- Monitor de voltaje y corriente INA219
- 6 pilas AA para los motores y un power bank para el ESP8266
- Teléfono Android con IP Webcam

El conexionado completo está en [PINOUT.md](PINOUT.md).

## Instalación

Se necesita Python 3.12 o superior, [PlatformIO](https://platformio.org/) y, de preferencia, una GPU NVIDIA.

1. Instalar PyTorch (versión CUDA) siguiendo las instrucciones de [pytorch.org](https://pytorch.org/).
2. Instalar el resto de las dependencias:

   ```bash
   pip install -r requirements.txt
   ```

3. Copiar `src/secrets.h.example` a `src/secrets.h` y completar la red Wi-Fi y los datos MQTT. Este archivo está en `.gitignore` y **no se debe subir**. Conviene definir `SETUP_AP_PASS` y `LAN_KEY` propias, porque el valor por defecto es público.
4. Cargar el firmware por USB la primera vez:

   ```bash
   pio run -e nodemcuv2 -t upload
   ```

   Las siguientes veces se puede cargar por Wi-Fi con `pio run -e nodemcuv2_ota -t upload`.

### Cambiar de red Wi-Fi sin reprogramar

Si la placa no logra conectarse a una red conocida, crea el punto de acceso `Rover-Setup` (clave por defecto `rover1234`). Al conectarse, se abre una página (`http://192.168.4.1`) para ingresar la nueva red. Solo funciona con redes de 2,4 GHz sin portal de acceso.

## Uso

Abrir IP Webcam en el teléfono, anotar su dirección IP y ejecutar:

```bash
python -m rover --ip <IP_del_telefono>
```

Luego abrir <http://localhost:8000>. Mantener el vehículo quieto unos segundos para calibrar el rumbo. Las primeras pruebas se hacen **con las ruedas en el aire**.

| Tecla | Acción |
|---|---|
| W A S D o flechas | Conducir (mantener presionada) |
| M | Alternar modo automático |
| X | Detener |
| Espacio o Esc | Parada de emergencia |
| R | Grabar |
| F | Luz del teléfono |

Opciones útiles:

| Opción | Efecto |
|---|---|
| `--fake` | Simulación completa sin hardware |
| `--record` | Graba desde el inicio |
| `--cloud` | Usa MQTT en la nube en vez de la LAN |
| `--no-vision` | No carga el modelo (desactiva también modo automático y mapa) |
| `--rover <host>` | Dirección de la placa (por defecto `rover.local`) |

### Grabaciones y mapa

Las grabaciones quedan en `tests/data/run_*` (excluidas del repositorio).

```bash
python -m rover.replay tests/data/run_X            # reproducir en la interfaz
python -m rover.replay tests/data/run_X --export   # genera mapa.png y demo.mp4
```

## Calibración

| Archivo | Contenido |
|---|---|
| `camera.json` | Altura, inclinación y campo visual de la cámara |
| `mapping_cal.json` | Velocidad del vehículo y deriva del giroscopio |

Los valores incluidos corresponden a este vehículo; hay que medirlos de nuevo en otro. Para el mapa, primero la velocidad y después la deriva:

```bash
# tramo recto medido con huincha (ejemplo: 150 cm)
python -m rover.mapping.calibrate tests/data/run_X --tape 150 --write
# recorrido que termina exactamente donde empezó
python -m rover.mapping.calibrate tests/data/run_X --loop --write
```

## Pruebas y diagnóstico

```bash
python -m pytest -q                 # pruebas sin hardware
python -m tests.bench_safety        # seguridad en la placa real (ruedas en el aire)
python -m tests.check_i2c           # sensores I2C (se esperan las direcciones 41 y 64)
python -m tools.wiring --identify   # corregir el sentido de los motores (ruedas en el aire)
python -m tools.latency             # medir el retardo de la comunicación
```

`bench_safety`, `check_i2c` y `wiring` usan MQTT: cerrar la interfaz antes de ejecutarlos.

## Estructura

```
src/             firmware del ESP8266
rover/link.py    comunicación y seguridad (lan.py: enlace directo)
rover/phone.py   video, rumbo e inclinación
rover/vision/    detección de piso y distancias
rover/mapping/   mapa de ocupación y calibración
rover/behavior/  modo automático
rover/gui/       interfaz web (FastAPI)
rover/recorder.py, replay.py   grabación y reproducción
tests/           pruebas
tools/           utilidades de diagnóstico
```

## Limitaciones

- El mapa es aproximado: sin encoders, el error de posición se acumula.
- El ToF se usa para evitar choques, pero no se combina con la cámara en el mapa.
- En las mediciones, el ToF marcó unos 12 cm de más entre 10 y 30 cm, y no es confiable sobre 50 cm con objetos pequeños.
- Las patas delgadas, los reflejos o la base blanca de un muro pueden confundirse con piso.
- No hay sensor trasero: al liberarse de un atasco, el retroceso es a ciegas.
- El modo automático es experimental y requiere supervisión.
