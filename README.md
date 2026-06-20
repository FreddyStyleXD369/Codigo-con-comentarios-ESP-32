# Codigo-con-comentarios-ESP-32
/*
 * =====================================================================
 *  WRO Future Engineers 2026 — ESP32-S3 (MAESTRO)
 * =====================================================================
 *  Qué hace este código:
 *    - Captura imágenes con la cámara en tiempo real
 *    - Convierte los colores de RGB a HSV (mejor detección con distintas luces)
 *    - Detecta si hay un pilar ROJO o VERDE en el centro de la imagen
 *    - Envía el comando correcto al Arduino por Serial:
 *        "PR" → Pilar Rojo detectado
 *        "PV" → Pilar Verde detectado
 *        "GC" → Sin pilar, seguir al centro
 *
 *  IMPORTANTE: En Arduino IDE, al crear el proyecto del ESP32,
 *    seleccionar como placa: "AI Thinker ESP32-CAM" o tu placa específica.
 *    Si usas otro modelo de ESP32-S3 con cámara, ajusta los pines
 *    en la sección "CONFIGURACION DE PINES DE CAMARA".
 *
 *  Librería necesaria:
 *    - ESP32 board package (incluye esp_camera.h automáticamente)
 *      Instalar desde: Archivo → Preferencias → URLs adicionales:
 *      https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
 * =====================================================================
 */

#include "esp_camera.h"
#include <Arduino.h>

// ====================================================================
// CONFIGURACION DE PINES DE LA CAMARA
// ====================================================================
// Descomentar el bloque que corresponda a tu modelo de placa:

// --- OPCION A: AI-THINKER ESP32-CAM (la más común) ---
#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM   0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM     5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22

/*
// --- OPCION B: ESP32-S3-EYE ---
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5
#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM     8
#define Y3_GPIO_NUM     9
#define Y2_GPIO_NUM    11
#define VSYNC_GPIO_NUM  6
#define HREF_GPIO_NUM   7
#define PCLK_GPIO_NUM  13
*/

// ====================================================================
// CONFIGURACION DEL SERIAL HACIA EL ARDUINO
// ====================================================================
// El ESP32 envía comandos al Arduino por este pin TX.
// Conectar este pin al D0 (RX) del Arduino.
// Ajustar al número de GPIO físico de tu placa ESP32-S3.
#define PIN_TX_ARDUINO 1   // GPIO1 = TX del UART0 en muchos ESP32-S3
                           // En AI-THINKER ESP32-CAM no se usa Serial1,
                           // se usa Serial directamente (pin TX/IO1)

// ====================================================================
// UMBRALES DE DETECCION DE COLOR (CALIBRAR EN LA PISTA)
// ====================================================================
// Los valores están en escala HSV: H (0-180), S (0-255), V (0-255)
// Nota: Hue está en escala 0-180 (convención OpenCV, = ángulo / 2)

// --- ROJO ---
// El rojo ocupa dos rangos en Hue: cerca de 0 y cerca de 180
const int ROJO_H_MIN1 = 0,   ROJO_H_MAX1 = 8;   // Rojo bajo
const int ROJO_H_MIN2 = 172, ROJO_H_MAX2 = 180;  // Rojo alto
const int ROJO_S_MIN  = 120;  // Saturación mínima
const int ROJO_V_MIN  = 80;   // Brillo mínimo

// --- VERDE ---
const int VERDE_H_MIN = 35, VERDE_H_MAX = 80;  // Verde
const int VERDE_S_MIN = 80;
const int VERDE_V_MIN = 60;

// --- MAGENTA (para detectar marcas del estacionamiento) ---
const int MAGENTA_H_MIN = 130, MAGENTA_H_MAX = 160;
const int MAGENTA_S_MIN = 100;
const int MAGENTA_V_MIN = 80;

// Mínimo de píxeles para confirmar que hay un pilar
// Si hay muchas falsas alarmas: subir este número
// Si no detecta bien: bajarlo
const int UMBRAL_PIXELES_PILAR = 300;

// Mínimo de píxeles magenta para detectar zona de estacionamiento
const int UMBRAL_PIXELES_MAGENTA = 100;

// Intervalo entre capturas (ms) — no saturar el serial del Arduino
const unsigned long INTERVALO_CAPTURA = 60;


// ====================================================================
// VARIABLES GLOBALES
// ====================================================================
unsigned long ultimaCaptura = 0;


// ====================================================================
// CONVERSION RGB → HSV
// ====================================================================
// Convierte un pixel RGB (0-255 cada canal) a HSV
// Salida: H en escala 0-180 (como OpenCV), S y V en 0-255
void rgbAHsv(uint8_t r, uint8_t g, uint8_t b,
             int &h, int &s, int &v) {

  float rf = r / 255.0f;
  float gf = g / 255.0f;
  float bf = b / 255.0f;

  float cmax = max(rf, max(gf, bf));
  float cmin = min(rf, min(gf, bf));
  float diff  = cmax - cmin;

  // Value (Brillo)
  v = (int)(cmax * 255.0f);

  // Saturation
  if (cmax < 0.001f) {
    s = 0;
    h = 0;
    return;
  }
  s = (int)((diff / cmax) * 255.0f);

  // Hue
  float hf = 0.0f;
  if (diff < 0.001f) {
    hf = 0.0f;
  } else if (cmax == rf) {
    hf = 60.0f * fmod((gf - bf) / diff, 6.0f);
  } else if (cmax == gf) {
    hf = 60.0f * ((bf - rf) / diff + 2.0f);
  } else {
    hf = 60.0f * ((rf - gf) / diff + 4.0f);
  }

  if (hf < 0.0f) hf += 360.0f;

  // Convertir a escala 0-180 (dividir entre 2)
  h = (int)(hf / 2.0f);
}


// ====================================================================
// VERIFICADORES DE COLOR
// ====================================================================
bool esRojo(int h, int s, int v) {
  bool rango1 = (h >= ROJO_H_MIN1 && h <= ROJO_H_MAX1);
  bool rango2 = (h >= ROJO_H_MIN2 && h <= ROJO_H_MAX2);
  return (rango1 || rango2) && (s >= ROJO_S_MIN) && (v >= ROJO_V_MIN);
}

bool esVerde(int h, int s, int v) {
  return (h >= VERDE_H_MIN && h <= VERDE_H_MAX) &&
         (s >= VERDE_S_MIN) && (v >= VERDE_V_MIN);
}

bool esMagenta(int h, int s, int v) {
  return (h >= MAGENTA_H_MIN && h <= MAGENTA_H_MAX) &&
         (s >= MAGENTA_S_MIN) && (v >= MAGENTA_V_MIN);
}


// ====================================================================
// ANALISIS DE IMAGEN
// ====================================================================
// Escanea la región central de la imagen y cuenta píxeles de cada color
// Retorna: 0 = nada, 1 = rojo, 2 = verde, 3 = magenta (estacionamiento)
int detectarColor(camera_fb_t *fb) {

  if (!fb) return 0;
  if (fb->format != PIXFORMAT_RGB565) return 0;

  int ancho = fb->width;   // 320 en QVGA
  int alto  = fb->height;  // 240 en QVGA

  // Región de análisis: tercio central de la imagen
  // (donde aparecerían los pilares al estar en la pista)
  int xIni = ancho / 3;
  int xFin = 2 * ancho / 3;
  int yIni = alto / 5;
  int yFin = 4 * alto / 5;

  int cntRojo    = 0;
  int cntVerde   = 0;
  int cntMagenta = 0;

  // Recorrer los píxeles de la región (saltando de 2 en 2 para mayor velocidad)
  for (int y = yIni; y < yFin; y += 2) {
    for (int x = xIni; x < xFin; x += 2) {

      // Obtener pixel en formato RGB565 (2 bytes por pixel)
      int idx = (y * ancho + x) * 2;
      uint8_t byte0 = fb->buf[idx];
      uint8_t byte1 = fb->buf[idx + 1];
      uint16_t pixel = ((uint16_t)byte0 << 8) | byte1;

      // Extraer componentes R, G, B del formato RGB565
      uint8_t r = ((pixel >> 11) & 0x1F) * 255 / 31;  // 5 bits → 8 bits
      uint8_t g = ((pixel >>  5) & 0x3F) * 255 / 63;  // 6 bits → 8 bits
      uint8_t b =  (pixel        & 0x1F) * 255 / 31;  // 5 bits → 8 bits

      // Convertir a HSV
      int h, s, v;
      rgbAHsv(r, g, b, h, s, v);

      // Contar por color
      if (esRojo(h, s, v))    cntRojo++;
      if (esVerde(h, s, v))   cntVerde++;
      if (esMagenta(h, s, v)) cntMagenta++;
    }
  }

  // Determinar qué color domina
  if (cntMagenta > UMBRAL_PIXELES_MAGENTA) {
    return 3; // Marcas de estacionamiento detectadas
  }
  if (cntRojo > UMBRAL_PIXELES_PILAR && cntRojo >= cntVerde) {
    return 1; // Pilar ROJO
  }
  if (cntVerde > UMBRAL_PIXELES_PILAR && cntVerde > cntRojo) {
    return 2; // Pilar VERDE
  }

  return 0; // Sin detección
}


// ====================================================================
// SETUP — Se ejecuta UNA VEZ al encender el ESP32
// ====================================================================
void setup() {

  // Serial para depuración (ver mensajes en el Monitor Serie del IDE)
  // Este Serial0 ES EL MISMO que va al Arduino (pin TX → D0 Arduino)
  Serial.begin(9600);
  delay(500);

  Serial.println("Iniciando camara WRO 2026...");

  // --- Configuracion de la camara ---
  camera_config_t config;

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;         // 20 MHz
  config.pixel_format = PIXFORMAT_RGB565; // Para análisis de color (NO JPEG)
  config.frame_size   = FRAMESIZE_QVGA;  // 320×240 px (buen balance velocidad/calidad)
  config.jpeg_quality = 12;
  config.fb_count     = 1;               // 1 frame buffer (ahorra memoria)

  // Inicializar la camara
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("ERROR: No se pudo iniciar la camara. Codigo: 0x%x\n", err);
    Serial.println("Verificar conexiones y pines de la camara.");
    // Quedarse aquí si hay error (evitar enviar comandos al Arduino)
    while (1) { delay(1000); }
  }

  // Opcional: ajustar brillo/saturacion de la camara para mejor deteccion
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_saturation(s, 1);    // Saturación alta (colores más vivos)
    s->set_contrast(s, 1);      // Contraste alto
    s->set_brightness(s, 0);    // Brillo neutro
    s->set_whitebal(s, 1);      // Balance de blancos automático
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1); // Exposición automática
  }

  Serial.println("Camara lista. Iniciando deteccion de colores...");
  ultimaCaptura = millis();
}


// ====================================================================
// LOOP PRINCIPAL — Se ejecuta continuamente
// ====================================================================
void loop() {

  // Controlar la frecuencia de captura
  if (millis() - ultimaCaptura < INTERVALO_CAPTURA) return;
  ultimaCaptura = millis();

  // Capturar un frame de la camara
  camera_fb_t *fb = esp_camera_fb_get();

  if (!fb) {
    // Error al capturar — intentar de nuevo en el siguiente ciclo
    Serial.println("Error capturando imagen.");
    return;
  }

  // Analizar el frame para detectar color
  int colorDetectado = detectarColor(fb);

  // Liberar el frame buffer (MUY IMPORTANTE: siempre liberar)
  esp_camera_fb_return(fb);

  // Enviar comando al Arduino según el color detectado
  switch (colorDetectado) {

    case 1:
      // Pilar ROJO → el Arduino debe pasar por la DERECHA
      Serial.println("Pilar ROJO → enviando PR");
      Serial.println("PR");  // Este println va al Arduino (D0-RX)
      break;

    case 2:
      // Pilar VERDE → el Arduino debe pasar por la IZQUIERDA
      Serial.println("Pilar VERDE → enviando PV");
      Serial.println("PV");
      break;

    case 3:
      // Marcas MAGENTA del estacionamiento detectadas
      // El Arduino ya maneja el estacionamiento por vueltas,
      // pero enviamos señal extra de confirmación
      Serial.println("Magenta (estacionamiento) → enviando GC");
      Serial.println("GC");
      break;

    default:
      // Sin pilar → seguir recto / seguir paredes
      Serial.println("GC");
      break;
  }
}

/*
 * =====================================================================
 *  NOTAS DE CALIBRACION
 * =====================================================================
 *
 *  Si el robot esquiva en la dirección EQUIVOCADA:
 *    → Intercambiar SERVO_DERECHA y SERVO_IZQUIERDA en arduino_esclavo.ino
 *
 *  Si el robot NO detecta los pilares con luz ambiental variable:
 *    → Ajustar ROJO_S_MIN y VERDE_S_MIN (bajar si no detecta, subir si hay falsas alarmas)
 *    → Ajustar ROJO_V_MIN y VERDE_V_MIN según el nivel de luz de la sala
 *
 *  Si el robot detecta colores incorrectos (confunde rojo con verde):
 *    → Los bytes del pixel pueden estar invertidos según el modelo de cámara
 *    → Cambiar la línea del pixel:
 *       ANTES: uint16_t pixel = ((uint16_t)byte0 << 8) | byte1;
 *       DESPUES: uint16_t pixel = ((uint16_t)byte1 << 8) | byte0;
 *
 *  Si quieres ver los valores HSV en tiempo real para calibrar:
 *    → Agregar en detectarColor(): Serial.printf("H:%d S:%d V:%d\n", h, s, v);
 *
 *  Para el UMBRAL_PIXELES_PILAR:
 *    → Si detecta pilares cuando no hay → subir el umbral (ej: 500)
 *    → Si no detecta los pilares → bajar el umbral (ej: 150)
 *
 * =====================================================================
 */
