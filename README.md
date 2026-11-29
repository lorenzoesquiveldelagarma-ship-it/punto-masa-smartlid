# Punto Masa: tapa inteligente para masa madre

Proyecto en equipo de tres personas para **Gestión de la Tecnología** (Universidad Iberoamericana, otoño 2026).

Una tapa para frascos de masa madre que mide la altura de la masa con un sensor láser de tiempo de vuelo y avisa cuando duplicó su volumen.

## Hardware

- Waveshare ESP32-C6 con pantalla LCD de 1.47″ y LED RGB
- VL53L0X (distancia ToF) y BME280 (temperatura y humedad)
- Celda 18650 de 2600 mAh con cargador TP4056

## Contenido

- `firmware/`: sketch de Arduino. Lee los sensores cada 10 minutos, publica por WiFi/MQTT y duerme en *deep sleep* entre lecturas. La red WiFi y el broker se configuran desde un punto de acceso propio y se guardan en la memoria del ESP32; el código no lleva credenciales.
- `panel/`: panel web que muestra altura, temperatura, humedad y la fase de fermentación.
- `carcasa/`: STL de la tapa impresa en 3D (cubierta con ventana para la pantalla, cuerpo y anillo para un frasco Bormioli de 86 mm).

> La contraseña del punto de acceso de configuración (`AP_PASSWORD`) es un valor de desarrollo; cámbiala antes de usar el dispositivo fuera del laboratorio.
