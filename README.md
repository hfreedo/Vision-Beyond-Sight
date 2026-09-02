<div align="center">

# VISION BEYOND SIGHT

### Bastón Inteligente Anticaídas & Telemetría Espacial Asistiva

![Release](https://img.shields.io/badge/release-v1.0.0-f59e0b?style=for-the-badge)
![Windows](https://img.shields.io/badge/Windows-10%20%7C%2011-0078D4?style=for-the-badge&logo=windows11&logoColor=white)
![Arduino](https://img.shields.io/badge/Arduino-Nano-00878F?style=for-the-badge&logo=arduino&logoColor=white)
![Sensor](https://img.shields.io/badge/MPU--6050-Giroscopio%20%7C%20IMU-ea580c?style=for-the-badge)
![Estado](https://img.shields.io/badge/estado-tecnolog%C3%ADa%20asistiva-16a34a?style=for-the-badge)

Plataforma de orientación espacial en tiempo real, detección acústica de obstáculos, prevención biomecánica de caídas y telemetría asistiva para personas con discapacidad visual.

[**DESCARGAR VISION BEYOND SIGHT PARA WINDOWS (PORTABLE)**](https://github.com/hfreedo/Vision-Beyond-Sight/releases/latest)

</div>

---

## Vista previa

![Dashboard principal de Vision Beyond Sight](assets/vision-beyond-sight-dashboard.png)

---

## Funciones principales

| Área | Función |
|---|---|
| **Mapeo Espacial Polar** | Visualización en tiempo real del cono acústico ultrasónico y retícula orientada mediante el giroscopio MPU-6050 (*Yaw 360°*). |
| **Detección Situacional** | Sensor estático frontal con barrido angular adaptativo de 3 sectores (Izquierda, Frente, Derecha) ante proximidad o comando. |
| **Control Anticaídas & Suelo** | Inclinómetro postural con alertas inmediatas ante caídas accidentales y detección de escalones o desniveles negativos. |
| **Modo Demostración** | Exploración interactiva y evaluación clínica mediante simulación de telemetría sin requerir hardware físico conectado. |
| **Controlador CH340** | Paquete con asistente de instalación integrado para controladores USB de placas Arduino Nano compatibles. |
| **Distribución Portable** | Ejecutable nativo autónomo para Windows 10 y 11, listo para usar sin necesidad de tener Python instalado. |

---

## Descargar y ejecutar

1. Abre la sección [**Releases**](https://github.com/hfreedo/Vision-Beyond-Sight/releases).
2. Descarga el paquete `Vision_Beyond_Sight_v1.0.0_Windows_Portable.zip`.
3. Descomprime el archivo `.zip` en cualquier carpeta de tu computadora.
4. *(Opcional)* Si tu computadora no reconoce el Arduino Nano por USB, ejecuta `Instalar_Controlador_CH340.bat` y haz clic en **INSTALL**.
5. Haz doble clic en `Iniciar_Vision_Beyond_Sight.bat` o en `Vision_Beyond_Sight.exe`.
6. La plataforma abrirá automáticamente la interfaz web en tu navegador predeterminado en `http://localhost:8080`.

---

## Especificaciones de Hardware

| Componente | Función | Conexión Arduino Nano |
|---|---|---|
| **HC-SR04** | Sensor ultrasónico de distancia frontal y suelo | `TRIG: D7` / `ECHO: D8` |
| **MPU-6050 (GY-521)** | Giroscopio e Inclinómetro (*I2C*) | `SDA: A4` / `SCL: A5` |
| **SG90 Micro Servo** | Posicionamiento angular del sensor | `PWM: D9` (Fuente externa 5V) |
| **Buzzer Pasivo** | Retroalimentación auditiva y tono de aviso | `PWM: D6` |
| **HC-06 Bluetooth** | Módulo de telemetría inalámbrica SPP (9600 bps) | `TXD: D2` / `RXD: D3` (Divisor 3.3V) |

---

## Comandos del Bastón

Desde la interfaz o el monitor serie (USB a 115200 bps o Bluetooth a 9600 bps):
* `C` — Recalibrar nivel de suelo y postura de marcha normal.
* `P` — Ejecutar barrido exploratorio del entorno (3 sectores angulares).
* `M` — Alternar silenciamiento del buzzer sonoro (*Mute*).
* `R` — Reiniciar estado lógico de alarma de caída.

---

<div align="center">
Desarrollado como prototipo de tecnología asistiva para la autonomía y seguridad en la movilidad de personas no videntes.
</div>
