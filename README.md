# Medición de distancia por tiempo de vuelo con ESP32

Prototipo con FreeRTOS: al pulsar un botón se emite un pulso por el DAC (GPIO 25),
se espera el eco en el ADC (GPIO 34) y se calcula la distancia, que se envía por
puerto serie (9600 baudios).

## Limitaciones
- La velocidad configurada es la del sonido en aire (343 m/s). Medir con RF
  requeriría resolución de nanosegundos y otro método.
- Las interrupciones se desactivan mientras se espera el eco (hasta 50 ms);
  conviene reemplazarlo por captura con temporizador.
- GPIO 34 admite como máximo 3.3 V.
