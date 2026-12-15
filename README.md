# Robot péndulo invertido con ESP32

Robot autoequilibrado de dos ruedas (péndulo invertido) desarrollado para la asignatura de **Teoría de Control** del Grado en Robótica (USC, EPSE Lugo). El proyecto cubre todo el ciclo: **diseño de la PCB en KiCad, fabricación, firmware en el ESP32 y ajuste del controlador** sobre el sistema real.

<p align="center">
  <img src="docs/img/robot.jpg" width="70%" alt="Robot péndulo invertido montado">
</p>

## Hardware

PCB de diseño propio, una sola placa que integra la electrónica de control y de potencia:

| Componente | Función |
|---|---|
| **ESP32-DevKitC-32E** | Microcontrolador: lectura del sensor, filtro y lazo de control |
| **MPU-6050** | IMU (acelerómetro + giróscopo) por I²C para estimar la inclinación |
| **TB6612FNG** | Driver doble de puente H para los dos motores DC |
| **LM7805** + C1, C2 | Regulación a 5 V desde la batería |
| Bornas Pila1, Motor1, Motor2 | Conexión de batería y motores |
| Batería LiPo 2200 mAh + 2 motorreductores DC | Alimentación y tracción del robot |

<p align="center">
  <img src="docs/img/pcb_componentes.png" width="45%" alt="Serigrafía de la PCB">
  &nbsp;
  <img src="docs/img/pcb_cobre.png" width="45%" alt="Pistas de cobre de la PCB">
</p>

- Diseñada en **KiCad 8**, fabricada a partir de los Gerber incluidos en [`hardware/gerbers/`](hardware/gerbers/).
- Componentes *through-hole* para facilitar el montaje y la sustitución de módulos.

### Conexiones (ESP32)

| Señal | GPIO |
|---|---|
| Motor A: PWM / IN1 / IN2 | 5 / 0 / 2 |
| Motor B: PWM / IN1 / IN2 | 17 / 4 / 16 |
| STBY (TB6612FNG) | 15 |
| I²C SDA / SCL (MPU-6050) | 21 / 22 |

## Firmware

Programa en [`control_pendulo.ino`](control_pendulo.ino) (Arduino IDE, núcleo ESP32).

El lazo se ejecuta a **frecuencia fija de 200 Hz** (periodo de 5 ms medido con `micros()`), de modo que `dt` es constante y conocido.

1. **Estimación del ángulo**: filtro complementario que combina el giróscopo integrado (98 %) con el ángulo del acelerómetro (2 %). Así se aprovecha la respuesta rápida del giróscopo sin acumular deriva.
2. **Control**: lazo **PID** sobre el ángulo de inclinación con referencia 0° (vertical). La salida fija el sentido de giro (IN1/IN2) y la magnitud (PWM) de los motores a través del TB6612FNG.
   - **Saturación** de la salida al rango PWM (±255).
   - **Anti-windup**: el término integral está acotado para que no se acumule mientras los motores están saturados.
   - **Detección de caída**: si la inclinación supera 45°, los motores se paran y se reinicia el integral.
3. **Ajuste en tiempo real**: las ganancias se sintonizan por el monitor serie (115200 baudios) sin tener que recompilar:

| Tecla | Acción |
|---|---|
| `q` / `a` | Kp ± 1 |
| `w` / `s` | Ki ± 0.01 |
| `e` / `d` | Kd ± 0.1 |

<!-- Si apuntaste las ganancias finales con las que equilibraba, añádelas aquí. -->

## Estructura del repositorio

```
├── control_pendulo.ino      # Firmware principal
├── libraries/               # I2Cdev, MPU6050 y versiones previas del PID (discreto e IIR)
├── hardware/gerbers/        # Ficheros de fabricación de la PCB (KiCad 8)
└── docs/img/                # Imágenes del diseño
```

## Cómo usarlo

1. Instalar el soporte de ESP32 en el Arduino IDE y las librerías `I2Cdev` y `MPU6050`.
2. Cargar `control_pendulo.ino` en el ESP32-DevKitC.
3. Abrir el monitor serie a 115200 baudios y ajustar Kp, Ki y Kd con las teclas de la tabla.

## Mejoras previstas

- Usar directamente la velocidad angular del giróscopo como término derivativo, para reducir el ruido.
- Identificación del modelo del sistema para calcular las ganancias de forma analítica.

---
Carla Roibás García · Grado en Robótica, USC
