/*
 * ============================================================================
 * MICHI PASS - COMEDERO AUTOMÁTICO PARA GATOS (ESP32-S3 N8R2)
 * ============================================================================
 * Versión reducida: solo balanza (HX711 + celda de carga) y servo dispensador.
 * Se retiraron el lector RFID/NFC y los servos de las compuertas.
 *
 * Funcionalidades principales:
 *  1. Dosificación por peso en tiempo real (HX711) con corte dinámico según
 *     tasa de flujo (g/s), compensación de caída en vuelo y anti-sobrepaso.
 *  2. Integración con Firebase RTDB:
 *       - /dispositivo/        -> Estado Wi-Fi, peso en plato, alerta tolva, orden manual y latido.
 *       - /rutinas.json        -> Horarios programados desde la app móvil.
 *       - /logs.json           -> Registro histórico de dispensaciones.
 *       - /historial_rutinas/  -> Gramos servidos vs. comidos por sesión.
 *  3. Estimación de lo que comió el gato por disminución estable del peso
 *     del plato (reemplaza la medición que antes dependía del collar NFC).
 *  4. Sincronización de hora real vía NTP (GMT-6, El Salvador).
 *  5. Consola de pruebas y diagnóstico por Monitor Serie (115200 baudios).
 *
 * Placa en Arduino IDE: "ESP32S3 Dev Module"
 *   - Flash Size: 8MB  |  PSRAM: "QSPI PSRAM"
 *   - Si usas el conector USB nativo (marcado "USB"): USB CDC On Boot = Enabled
 * ============================================================================
 */

// --- Librerías estándar, conectividad y parseo JSON ---
#include <Arduino.h>       // Funciones base de Arduino para ESP32
#include <WiFi.h>          // Conexión a red Wi-Fi 2.4 GHz
#include <WiFiClientSecure.h> // Conexión cifrada HTTPS (necesaria en el core ESP32 v3)
#include <HTTPClient.h>    // Peticiones REST (GET, PUT, POST) hacia Firebase RTDB
#include <ArduinoJson.h>   // Deserialización del JSON de /rutinas.json
#include "time.h"          // Manejo de reloj interno sincronizado por NTP

// --- Librerías de periféricos de hardware ---
#include <ESP32Servo.h>    // Control PWM del servo dispensador (compatible con ESP32-S3)
#include "HX711.h"         // Lectura del amplificador de celda de carga de 24 bits
#include <Preferences.h>   // Memoria permanente (NVS) para guardar el factor de calibración

// ==========================================
// 1. CONFIGURACIÓN WI-FI, FIREBASE Y RELOJ
// ==========================================
const char* ssid          = "acastellanos_W";                                      // Nombre de la red Wi-Fi (2.4 GHz)
const char* password      = "Albiceleste.01$";                                        // Contraseña de la red Wi-Fi
const String firebaseUrl  = "https://comedero-para-gatos-dc54a-default-rtdb.firebaseio.com";  // URL base de Firebase RTDB (SIN '/' al final)

// Servidores NTP redundantes para sincronizar fecha y hora real por internet
const char* ntpServer1    = "pool.ntp.org";
const char* ntpServer2    = "time.nist.gov";
const char* ntpServer3    = "time.google.com";
const long gmtOffset_sec      = -6 * 3600; // Desfase horario GMT-6 (El Salvador) en segundos
const int  daylightOffset_sec = 0;         // Sin horario de verano

// ==========================================
// 2. DEFINICIÓN DE PINES (ESP32-S3 N8R2) Y PARÁMETROS
// ==========================================
// Pines elegidos por ser GPIO de uso general en el ESP32-S3:
//  - Se evitan los de arranque (strapping): GPIO 0, 3, 45 y 46.
//  - Se evitan GPIO 19 y 20 (USB nativo) y GPIO 43/44 (UART0 del monitor serie).
//  - Se evitan GPIO 26 a 32 (memoria flash y PSRAM internas del módulo N8R2).
// --- Balanza HX711 ---
#define DT_PIN                4     // Pin de datos (DOUT) del módulo HX711
#define SCK_PIN               5     // Pin de reloj (PD_SCK) del módulo HX711

// --- Servo Dispensador (MG995 360°, rotación continua) ---
#define SERVO_DISPENSADOR_PIN 6     // Pin PWM de señal del servo dosificador
// Pulso PWM (us) de giro continuo. En un servo 360°: ~1500 = detenido; menor o mayor = gira en cada sentido.
// Si gira al revés (no suelta comida), cambia 1000 por 2000. Más lejos de 1500 = más rápido.
#define SERVO_FEED_US         1200

// --- Dos velocidades ---
// Con el servo rápido hay ~14 g de comida en el aire a la vez, así que una ración pequeña se pasa o se queda corta.
// Por eso las raciones de hasta UMBRAL_RAPIDO_G se sirven completas en velocidad LENTA (más precisa),
// y las más grandes van rápido hasta faltar MARGEN_LENTO_G y terminan lento.
// SERVO_LENTO_US debe estar entre SERVO_FEED_US y 1500 (más cerca de 1500 = más lento).
// Si en lento el servo no se mueve, aléjalo de 1500 (ej. 1350); si suelta mucho, acércalo (ej. 1430).
#define SERVO_LENTO_US        1400
const float UMBRAL_RAPIDO_G                    = 100.0; // Raciones mayores que esto empiezan en velocidad rápida
const float MARGEN_LENTO_G                     = 15.0;  // En raciones grandes, gramos finales que se sirven en lento
const unsigned long TRANSICION_LENTO_MS        = 1200;  // Tiempo tras bajar la velocidad para que caiga lo que venía en el aire

// --- Seguridad por tiempo sin flujo / tolva vacía ---
const unsigned long TIMEOUT_GLOBAL_MS          = 60000; // Límite máximo total (ms) de una dispensa (60 s; la velocidad lenta tarda más)
const unsigned long TIMEOUT_SIN_FLUJO_MS       = 6000;  // Tiempo máximo (ms) sin aumento de peso -> asume tolva vacía/atasco
const float MIN_AVANCE_G                       = 1.0;   // Incremento mínimo (g) requerido para reiniciar el contador sin flujo

// --- Balanza, corte dinámico rápido y márgenes de error ---
float factorCalibracion                        = 467.1; // Factor de escala calibrado para la celda de carga
const float ZONA_MUERTA_PLATO                  = 1.5;   // Umbral (g) que pone a 0.0 lecturas residuales/deriva en reposo
const float ZONA_MUERTA_AVANCE                 = 0.4;   // Umbral (g) fino usado para mostrar y registrar gramos servidos
const float TOLERANCIA_FINAL_G                 = 2.0;   // Error aceptado (g) por debajo de la meta para dar por lista la ración
const float UMBRAL_MIN_REARRANQUE_G            = 8.5;   // Mitad de un bache mínimo (~17 g): evita un 2.º arranque si falta <= 8.5 g
const unsigned long TIEMPO_CAIDA_MS            = 2000;  // Espera (ms) tras frenar el motor para que termine de caer el alimento

// --- Parámetros del algoritmo de corte dinámico (vuelo estimado ≈ flujo_g_s * FACTOR_VUELO_S) ---
const int   VENTANA_FLUJO                      = 3;     // Cantidad de muestras recientes para calcular velocidad de caída (g/s)
const float FACTOR_VUELO_S                     = 1.2;  // Tiempo efectivo de vuelo (s) entre salida del rotor y lectura en plato
const float CAIDA_MIN_G                        = 2.5;   // Margen mínimo de frenado (g) incluso con flujo muy lento
const float CAIDA_MAX_G                        = 6.0;   // Tope de vuelo estimado (g) para no cortar prematuramente en ráfagas
const float MIN_PESO_CORTE_G                   = 2.0;   // Avance mínimo (g) en el tramo antes de habilitar el corte predictivo

// --- Estimación de consumo por peso (sin collar NFC) ---
const float CONSUMO_MIN_G                      = 2.0;   // Disminución mínima (g) para contar como alimento comido
const float ESTABILIDAD_G                      = 1.0;   // Diferencia máxima (g) entre 2 lecturas seguidas para considerarlas estables

// --- Variables de seguimiento de consumo por sesión (Dashboard /historial_rutinas) ---
String idSesionActual        = "";    // Clave única (YYYY-MM-DD_HH-MM-SS) de la última comida servida
float  gramosComidosSesion   = 0.0f;  // Acumulado de gramos consumidos por la mascota en la sesión vigente
String horaFueAComer         = "";    // Hora (HH:MM) en que se detectó el primer consumo de la sesión
float  pesoReferenciaConsumo = -1.0f; // Último peso estable del plato con el que se compara (-1 = sin referencia)
float  ultimaLecturaReposo   = -1.0f; // Lectura anterior en reposo, para confirmar que el peso está estable

// ==========================================
// 3. OBJETOS Y VARIABLES DE ESTADO
// ==========================================
HX711 balanza;
Servo servoDispensador;
Preferences memoria;   // Guarda el factor de calibración aunque se apague la placa

// Máquina de estados no bloqueante para el proceso de dispensación
enum EstadoDispensa {
  ESTADO_INACTIVO,     // Comedero en reposo esperando órdenes o rutinas
  ESTADO_DISPENSANDO,  // Motor girando en continuo mientras evalúa flujo y corte dinámico
  ESTADO_ESPERA_CAIDA  // Motor detenido; esperando TIEMPO_CAIDA_MS para validar peso estable
};

EstadoDispensa estadoDispensa = ESTADO_INACTIVO; // Estado actual de la máquina de dispensación

// --- Control de peso basado en meta total absoluta del plato ---
float  pesoBaseSesion      = 0.0f;     // Peso que había en el plato al iniciar la orden (para calcular lo agregado real)
float  pesoMetaTotal       = 0.0f;     // Peso total objetivo que debe haber en el plato al finalizar
float  pesoInicialTramo    = 0.0f;     // Peso crudo al arrancar el tramo actual de giro
float  ultimoPesoAvance    = 0.0f;     // Mayor incremento válido registrado en el tramo actual (control sin flujo)
float  pesoAnterior        = 0.0f;     // Lectura previa del HX711 para detectar y filtrar picos aislados (>12 g)
String origenDispensa      = "Manual"; // Etiqueta de origen para logs ("App Manual", "Rutina HH:MM", "Serial...", etc.)
bool   pesoBaseRegistrado  = false;    // True si pesoBaseSesion es válido para calcular los gramos agregados al detener
bool   faseLenta           = false;    // True cuando el motor ya bajó a SERVO_LENTO_US
unsigned long inicioFaseLenta = 0;     // Marca millis() del cambio a velocidad lenta

// --- Buffer circular para cálculo dinámico de flujo (g/s) ---
float         historialPeso[VENTANA_FLUJO];   // Últimas lecturas válidas de peso
unsigned long historialTiempo[VENTANA_FLUJO]; // Marcas millis() correspondientes a cada lectura
int           indiceHistorial   = 0;          // Posición de escritura actual en el buffer circular
int           muestrasHistorial = 0;          // Cantidad de muestras válidas almacenadas (0 a VENTANA_FLUJO)

// --- Temporizadores internos de dispensación ---
unsigned long inicioDispensa     = 0; // Marca millis() de inicio global (para TIMEOUT_GLOBAL_MS)
unsigned long tiempoUltimoAvance = 0; // Marca millis() del último aumento válido (para TIMEOUT_SIN_FLUJO_MS)
unsigned long marcaTiempoFase    = 0; // Marca millis() de entrada al estado actual (espera de caída)

// --- Temporizadores de sincronización con Firebase ---
unsigned long ultimoChequeoManual   = 0;  // Última consulta a /dispositivo/dispensar_ahora.json (cada 3 s)
unsigned long ultimoChequeoHorarios = 0;  // Última consulta a /rutinas.json (cada 5 s)
unsigned long ultimoEnvioPeso       = 0;  // Último reporte de peso en reposo (cada 5 s)
String        ultimoMinutoDispensado = ""; // Guarda "HH:MM" para no disparar la misma rutina dos veces en el mismo minuto

// --- Prototipos adelantados ---
float leerPesoPlato();
float leerCrudoMediana3();
void  iniciarDispensa(float metaTotalObjetivo, String origen);
void  detenerServo(const char* motivo, bool esAlertaTolva = false, bool registrarLog = true, bool esperarCaida = false);
void  comprobarHorariosFirebase(String horaSimulada = "", bool soloListar = false);
String ejecutarComando(String cmd, const String& via);
String textoJson(const String& t);

// ==========================================
// 4. FUNCIONES DE FIREBASE Y RELOJ NTP
// ==========================================

// Cliente HTTPS compartido. Desde la versión 3 del core de ESP32, HTTPClient ya no
// abre conexiones https:// sin un cliente seguro (daba "Error HTTP: -1").
// setInsecure() cifra la conexión sin validar el certificado del servidor.
WiFiClientSecure clienteSeguro;

// Prepara una petición HTTPS hacia una ruta de Firebase
bool abrirPeticion(HTTPClient& http, const String& ruta) {
  clienteSeguro.setInsecure();
  http.setTimeout(4000);
  return http.begin(clienteSeguro, firebaseUrl + ruta);
}

// Realiza una petición HTTP GET a una ruta de Firebase RTDB y devuelve el cuerpo si responde 200 OK
String leerDatoGET(String ruta) {
  if (WiFi.status() != WL_CONNECTED) return "";
  HTTPClient http;
  if (!abrirPeticion(http, ruta)) return "";
  int httpCode = http.GET();
  String payload = "";
  if (httpCode == HTTP_CODE_OK) {
    payload = http.getString();
  } else {
    Serial.printf("!! [Firebase GET %s] Error HTTP: %d\n", ruta.c_str(), httpCode);
  }
  http.end();
  return payload;
}

// Sobrescribe un nodo específico en Firebase RTDB mediante HTTP PUT con contenido JSON
void enviarDatoPUT(String ruta, String valorJson) {
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  if (!abrirPeticion(http, ruta)) return;
  http.addHeader("Content-Type", "application/json");
  int httpCode = http.PUT(valorJson);
  if (httpCode != HTTP_CODE_OK) Serial.printf("!! [Firebase PUT %s] Error HTTP: %d\n", ruta.c_str(), httpCode);
  http.end();
}

// Inserta un nuevo registro con clave autogenerada en Firebase RTDB (usado para /logs.json)
void enviarDatoPOST(String ruta, String valorJson) {
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  if (!abrirPeticion(http, ruta)) return;
  http.addHeader("Content-Type", "application/json");
  int httpCode = http.POST(valorJson);
  if (httpCode != HTTP_CODE_OK) Serial.printf("!! [Firebase POST %s] Error HTTP: %d\n", ruta.c_str(), httpCode);
  http.end();
}

// Devuelve la hora local actual en formato "HH:MM"
String obtenerHoraMinuto() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return "";
  char buffer[6];
  strftime(buffer, sizeof(buffer), "%H:%M", &timeinfo);
  return String(buffer);
}

// Devuelve la hora local con segundos "HH:MM:SS" para telemetría en Serial
String obtenerHoraSegundos() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return "--:--:--";
  char buffer[9];
  strftime(buffer, sizeof(buffer), "%H:%M:%S", &timeinfo);
  return String(buffer);
}

// Devuelve fecha y hora completas "YYYY-MM-DD HH:MM:SS" para los timestamps de /logs.json
String obtenerFechaCompleta() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return "2026-01-01 00:00:00";
  char buffer[25];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &timeinfo);
  return String(buffer);
}

// Genera un identificador para claves de Firebase "YYYY-MM-DD_HH-MM-SS"
String obtenerIdSesion() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return String(millis());
  char buffer[25];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d_%H-%M-%S", &timeinfo);
  return String(buffer);
}

// Normaliza formatos como "7:5", "07:05" o "07:05:00" al estándar "HH:MM"
String normalizarHoraHHMM(String h) {
  h.trim();
  int hh = -1, mm = -1;
  if (sscanf(h.c_str(), "%d:%d", &hh, &mm) == 2 &&
      hh >= 0 && hh <= 23 && mm >= 0 && mm <= 59) {
    char buf[6];
    snprintf(buf, sizeof(buf), "%02d:%02d", hh, mm);
    return String(buf);
  }
  return h;
}

// Convierte de forma tolerante un campo JSON a bool (acepta true/false, 1/0 o texto "true"/"1")
bool parsearBool(JsonVariant v) {
  if (v.is<bool>()) return v.as<bool>();
  if (v.is<int>()) return v.as<int>() != 0;
  if (v.is<const char*>()) {
    String s = v.as<const char*>();
    s.trim();
    return s.equalsIgnoreCase("true") || s == "1";
  }
  return false;
}

// Convierte de forma tolerante un campo JSON a float (acepta números o cadenas numéricas como "30")
float parsearFloat(JsonVariant v) {
  if (v.is<float>() || v.is<double>() || v.is<int>() || v.is<long>()) return v.as<float>();
  if (v.is<const char*>()) return String(v.as<const char*>()).toFloat();
  return 0.0f;
}

// ==========================================
// 5. FUNCIONES DE BALANZA, FLUJO DINÁMICO Y MOTOR
// ==========================================

// Anula a 0.0 g cualquier valor dentro de [-umbral, +umbral] para ocultar deriva térmica o ruido
float aplicarZonaMuerta(float valor, float umbral = ZONA_MUERTA_PLATO) {
  return (fabs(valor) < umbral) ? 0.0f : valor;
}

// Promedia 'muestras' lecturas del HX711 y aplica la zona muerta de plato en reposo
float leerPeso(int muestras) {
  return aplicarZonaMuerta(balanza.get_units(muestras), ZONA_MUERTA_PLATO);
}

// Toma 3 lecturas consecutivas y retorna su mediana para descartar picos eléctricos aislados
float leerCrudoMediana3() {
  float a = balanza.get_units(1);
  float b = balanza.get_units(1);
  float c = balanza.get_units(1);

  if (a > b) { float tmp = a; a = b; b = tmp; }
  if (b > c) { float tmp = b; b = c; c = tmp; }
  if (a > b) { float tmp = a; a = b; b = tmp; }
  return b;
}

// Devuelve el peso disponible en el plato filtrado con mediana de 3 y acotado a >= 0.0 g
float leerPesoPlato() {
  float peso = aplicarZonaMuerta(leerCrudoMediana3(), ZONA_MUERTA_PLATO);
  return (peso > 0.0f) ? peso : 0.0f;
}

// Apaga el servo: quita la señal PWM y deja el pin en BAJO.
// Sin pulsos, un servo de rotación continua se queda quieto (evita giros solos al arrancar o al detenerse).
void apagarServo() {
  servoDispensador.detach();
  pinMode(SERVO_DISPENSADOR_PIN, OUTPUT);
  digitalWrite(SERVO_DISPENSADOR_PIN, LOW);
}

// Enciende el servo dispensador conectando su señal PWM y enviando el pulso de giro continuo
void arrancarMotorDispensador(int pulsoUs = SERVO_FEED_US) {
  servoDispensador.attach(SERVO_DISPENSADOR_PIN, 300, 2500);
  servoDispensador.writeMicroseconds(pulsoUs);
}

// Reinicia el buffer circular de cálculo de flujo antes de cada arranque de motor
void reiniciarVentanaFlujo() {
  indiceHistorial = 0;
  muestrasHistorial = 0;
}

// Inserta una nueva pareja (peso, tiempo) en el buffer circular
void registrarMuestraFlujo(float pesoActual, unsigned long ahora) {
  historialPeso[indiceHistorial] = pesoActual;
  historialTiempo[indiceHistorial] = ahora;
  indiceHistorial = (indiceHistorial + 1) % VENTANA_FLUJO;
  if (muestrasHistorial < VENTANA_FLUJO) {
    muestrasHistorial++;
  }
}

// Calcula la tasa de caída (g/s) comparando la muestra más reciente con la más antigua de la ventana
float calcularFlujoGs() {
  if (muestrasHistorial < 2) return 0.0f;

  int idxMasReciente = (indiceHistorial - 1 + VENTANA_FLUJO) % VENTANA_FLUJO;
  int idxMasAntiguo  = (muestrasHistorial < VENTANA_FLUJO) ? 0 : indiceHistorial;

  unsigned long dtMs = historialTiempo[idxMasReciente] - historialTiempo[idxMasAntiguo];
  if (dtMs < 20) return 0.0f;

  float dw = historialPeso[idxMasReciente] - historialPeso[idxMasAntiguo];
  if (dw <= 0.0f) return 0.0f;

  return (dw * 1000.0f) / (float)dtMs;
}

// Proyecta cuántos gramos caerán tras frenar el servo, acotado entre [CAIDA_MIN_G, CAIDA_MAX_G]
float estimarCaidaEnVuelo(float flujoGs) {
  float estimada = flujoGs * FACTOR_VUELO_S;
  return constrain(estimada, CAIDA_MIN_G, CAIDA_MAX_G);
}

// Evalúa el peso real en el plato antes de mover el motor; si aún falta comida, inicia el giro continuo
void iniciarGiroDispensador(unsigned long ahora) {
  float pesoActualCrudo = leerCrudoMediana3();
  float pesoActualLimpio = aplicarZonaMuerta(pesoActualCrudo, ZONA_MUERTA_PLATO);
  if (pesoActualLimpio < 0.0f) pesoActualLimpio = 0.0f;

  float faltanteReal = pesoMetaTotal - pesoActualLimpio;

  if (faltanteReal <= TOLERANCIA_FINAL_G) {
    detenerServo("Meta ya alcanzada en el plato (sin nuevo giro)", false, true, false);
    return;
  }

  pesoInicialTramo = pesoActualCrudo;
  ultimoPesoAvance = 0.0f;
  pesoAnterior = pesoActualCrudo;
  reiniciarVentanaFlujo();

  tiempoUltimoAvance = ahora;
  marcaTiempoFase = ahora;
  estadoDispensa = ESTADO_DISPENSANDO;

  // Si falta poco, arranca directo en velocidad lenta; si no, rápido y baja al acercarse
  faseLenta = (faltanteReal <= UMBRAL_RAPIDO_G);
  inicioFaseLenta = ahora - TRANSICION_LENTO_MS; // sin transición si arranca lento
  arrancarMotorDispensador(faseLenta ? SERVO_LENTO_US : SERVO_FEED_US);

  Serial.printf("   -> Dispensando %s (en plato: %.1f g | faltan: +%.1f g | meta total: %.1f g)...\n",
                faseLenta ? "LENTO" : "RAPIDO", pesoActualLimpio, faltanteReal, pesoMetaTotal);
}

// ==========================================
// 6. CONTROL DE DISPENSA Y REGISTRO EN FIREBASE
// ==========================================

// Finaliza la dispensación, mide el peso estabilizado y reporta resultados/alertas a Firebase
void detenerServo(const char* motivo, bool esAlertaTolva, bool registrarLog, bool esperarCaida) {
  apagarServo();
  estadoDispensa = ESTADO_INACTIVO;
  Serial.printf(">> DETENIDO: %s\n", motivo);

  if (esperarCaida) {
    delay(TIEMPO_CAIDA_MS);
  }

  float pesoAgregado = 0.0f;
  float pesoTotalLimpio = 0.0f;

  if (balanza.wait_ready_timeout(250)) {
    float pesoFinalCrudo = leerCrudoMediana3();
    pesoTotalLimpio = aplicarZonaMuerta(pesoFinalCrudo, ZONA_MUERTA_PLATO);
    if (pesoTotalLimpio < 0.0f) pesoTotalLimpio = 0.0f;

    pesoAgregado = pesoBaseRegistrado
                   ? aplicarZonaMuerta(pesoTotalLimpio - pesoBaseSesion, ZONA_MUERTA_AVANCE)
                   : 0.0f;
    if (pesoAgregado < 0.0f) pesoAgregado = 0.0f;

    Serial.printf("   Agregado real: %.1f g | Total en plato: %.1f g\n\n", pesoAgregado, pesoTotalLimpio);
    enviarDatoPUT("/dispositivo/peso_actual_plato.json", String((int)round(pesoTotalLimpio)));
  }

  pesoBaseRegistrado = false;

  if (esAlertaTolva) {
    enviarDatoPUT("/dispositivo/tolva_baja.json", "true");
  } else if (registrarLog) {
    enviarDatoPUT("/dispositivo/tolva_baja.json", "false");
    String fecha = obtenerFechaCompleta();
    String detalle = String((int)round(pesoAgregado)) + "g servidos (" + origenDispensa + ")";
    String logJson = "{\"tipo\":\"dispensacion\",\"detalle\":\"" + detalle + "\",\"timestamp\":\"" + fecha + "\"}";
    enviarDatoPOST("/logs.json", logJson);

    // Crea el nodo de seguimiento para cruzar lo servido contra lo que el gato coma después
    idSesionActual = obtenerIdSesion();
    gramosComidosSesion = 0.0f;
    horaFueAComer = "";
    pesoReferenciaConsumo = pesoTotalLimpio; // Lo servido es el punto de partida para medir el consumo
    ultimaLecturaReposo = -1.0f;
    String horaDisp = obtenerHoraMinuto();
    String sesionJson = "{\"origen\":\"" + origenDispensa + "\","
                        "\"hora_dispensado\":\"" + horaDisp + "\","
                        "\"gramos_servidos\":" + String((int)round(pesoAgregado)) + ","
                        "\"hora_fue_a_comer\":\"Pendiente\","
                        "\"gramos_comidos\":0}";
    enviarDatoPUT("/historial_rutinas/" + idSesionActual + ".json", sesionJson);
  }
}

// Cancela cualquier dispensa activa (usado por parada manual 's', tara 't' y calibración 'c')
void interrumpirSiActivo(const char* motivo) {
  if (estadoDispensa != ESTADO_INACTIVO) {
    detenerServo(motivo, false, false, false);
  } else {
    pesoBaseRegistrado = false;
  }
}

// Inicia una orden de dispensación hacia 'metaTotalObjetivo' (peso total deseado en el plato)
void iniciarDispensa(float metaTotalObjetivo, String origen) {
  if (metaTotalObjetivo <= 0.0f || estadoDispensa != ESTADO_INACTIVO) return;

  pesoBaseSesion = balanza.wait_ready_timeout(200) ? leerPesoPlato() : 0.0f;
  pesoBaseRegistrado = true;

  pesoMetaTotal = metaTotalObjetivo;
  origenDispensa = origen;

  unsigned long ahora = millis();
  inicioDispensa = ahora;
  tiempoUltimoAvance = ahora;
  marcaTiempoFase = ahora;

  Serial.printf(">> DISPENSANDO hasta %.1f g totales [%s]...\n", pesoMetaTotal, origen.c_str());
  iniciarGiroDispensador(ahora);
}

// Avanza la máquina de estados no bloqueante de dosificación en cada iteración del loop()
void actualizarDispensa() {
  if (estadoDispensa == ESTADO_INACTIVO) return;

  unsigned long ahora = millis();

  // Protección global ante cualquier fallo prolongado
  if (ahora - inicioDispensa >= TIMEOUT_GLOBAL_MS) {
    detenerServo("SEGURIDAD: Timeout global alcanzado", true, false, true);
    return;
  }

  switch (estadoDispensa) {
    // Fase 1: Monitorea cada muestra del HX711, calcula flujo (g/s) y corta al proyectar la meta
    case ESTADO_DISPENSANDO:
      if (balanza.is_ready()) {
        float pesoActual = balanza.get_units(1);
        float delta = pesoActual - pesoAnterior;
        bool esPicoAislado = (delta > 12.0f); // Filtra saltos irreales por golpes o ruido
        pesoAnterior = pesoActual;

        if (!esPicoAislado) {
          float avanceTramo = pesoActual - pesoInicialTramo;
          registrarMuestraFlujo(pesoActual, ahora);

          // Reinicia el vigilante de tolva vacía cada vez que confirma un aumento real de peso
          if (avanceTramo >= ultimoPesoAvance + MIN_AVANCE_G) {
            ultimoPesoAvance = avanceTramo;
            tiempoUltimoAvance = ahora;
          }

          float flujoGs = calcularFlujoGs();
          float caidaEstimada = estimarCaidaEnVuelo(flujoGs);
          float pesoProyectado = pesoActual + caidaEstimada;

          Serial.printf("[Disp] %.1f/%.1f g | Flujo:%4.1f g/s | Est:%.1f g\n",
                        aplicarZonaMuerta(pesoActual, ZONA_MUERTA_AVANCE),
                        pesoMetaTotal, flujoGs, pesoProyectado);

          float metaTramo = pesoMetaTotal - pesoInicialTramo;
          float avanceMinCorte = min(MIN_PESO_CORTE_G, max(0.5f, metaTramo * 0.35f));

          // Fase rápida: al proyectar que llegará cerca de la meta, baja a velocidad lenta
          if (!faseLenta && (avanceTramo >= avanceMinCorte) && (muestrasHistorial >= 2) &&
              (pesoProyectado >= pesoMetaTotal - MARGEN_LENTO_G)) {
            faseLenta = true;
            inicioFaseLenta = ahora;
            tiempoUltimoAvance = ahora;
            servoDispensador.writeMicroseconds(SERVO_LENTO_US);
            Serial.printf("   -> Bajando a velocidad LENTA (plato %.1f g, flujo %.1f g/s)\n", pesoActual, flujoGs);
          }

          // Tras bajar la velocidad, espera a que caiga lo que venía en el aire y reinicia la medición de flujo
          bool enTransicion = faseLenta && (ahora - inicioFaseLenta < TRANSICION_LENTO_MS);
          static bool flujoReiniciado = true;
          if (enTransicion) {
            flujoReiniciado = false;
          } else if (faseLenta && !flujoReiniciado) {
            reiniciarVentanaFlujo();
            registrarMuestraFlujo(pesoActual, ahora);
            flujoReiniciado = true;
          }

          // Corte directo si ya casi llega a la meta, o predictivo sumando la comida en vuelo (solo en fase lenta)
          bool corteDirecto = (pesoActual >= (pesoMetaTotal - CAIDA_MIN_G));
          bool cortePredictivo = faseLenta && !enTransicion &&
                                 (muestrasHistorial >= 2) &&
                                 (pesoProyectado >= pesoMetaTotal);

          if (corteDirecto || cortePredictivo) {
            apagarServo();
            estadoDispensa = ESTADO_ESPERA_CAIDA;
            marcaTiempoFase = ahora;
            Serial.printf("   -> Corte (Plato %.1f g, Flujo %.1f g/s, vuelo +%.1f g), esperando caida (%lu ms)...\n",
                          pesoActual, flujoGs, caidaEstimada, TIEMPO_CAIDA_MS);
            return;
          }
        } else {
          Serial.printf("[Disp] %.1f/%.1f g (pico ignorado)\n",
                        aplicarZonaMuerta(pesoActual, ZONA_MUERTA_AVANCE), pesoMetaTotal);
        }
      }

      // Si no hay flujo durante TIMEOUT_SIN_FLUJO_MS, detiene y levanta alerta de tolva baja
      if (ahora - tiempoUltimoAvance >= TIMEOUT_SIN_FLUJO_MS) {
        detenerServo("SEGURIDAD: Sin flujo detectado o tolva vacia", true, false, false);
      }
      break;

    // Fase 2: Espera a que caiga y se asiente la comida en vuelo para decidir si terminar o dar otro tramo
    case ESTADO_ESPERA_CAIDA:
      if (ahora - marcaTiempoFase >= TIEMPO_CAIDA_MS) {
        if (!balanza.is_ready()) {
          if (ahora - marcaTiempoFase >= TIEMPO_CAIDA_MS + TIMEOUT_SIN_FLUJO_MS) {
            detenerServo("SEGURIDAD: HX711 sin respuesta tras caida", false, false, false);
          }
          return;
        }

        float pesoActualPlato = leerPesoPlato();
        float faltante = pesoMetaTotal - pesoActualPlato;
        Serial.printf("[Estabilizado] Plato: %.1f / %.1f g (faltan %.1f g)\n",
                      pesoActualPlato, pesoMetaTotal,
                      faltante > 0.0f ? faltante : 0.0f);

        if (faltante <= TOLERANCIA_FINAL_G) {
          detenerServo("Peso objetivo alcanzado", false, true, false);
          return;
        }

        // Protección anti-sobrepaso: no vuelve a arrancar si falta menos de medio bache físico
        if (faltante <= UMBRAL_MIN_REARRANQUE_G) {
          detenerServo("Racion completada (evitado sobrepaso por bache minimo)", false, true, false);
          return;
        }

        iniciarGiroDispensador(millis());
      }
      break;

    default:
      break;
  }
}

// ==========================================
// 7. ESTIMACIÓN DE CONSUMO POR PESO
// ==========================================
// Sin collar NFC no se sabe cuándo llega el gato, así que el consumo se estima
// cuando el peso del plato baja y se mantiene estable en dos lecturas seguidas.
// Las subidas momentáneas (el gato apoyando la cabeza o una pata) se ignoran.
void actualizarConsumo(float pesoActual) {
  if (idSesionActual == "" || pesoReferenciaConsumo < 0.0f) return;

  bool estable = (ultimaLecturaReposo >= 0.0f) &&
                 (fabs(pesoActual - ultimaLecturaReposo) <= ESTABILIDAD_G);
  ultimaLecturaReposo = pesoActual;
  if (!estable) return;

  float disminucion = pesoReferenciaConsumo - pesoActual;

  if (disminucion >= CONSUMO_MIN_G) {
    gramosComidosSesion += disminucion;
    pesoReferenciaConsumo = pesoActual;
    if (horaFueAComer == "") horaFueAComer = obtenerHoraMinuto();

    Serial.printf(">> El gato comio %.1f g (Total en la sesion: %.1f g)\n", disminucion, gramosComidosSesion);
    enviarDatoPUT("/historial_rutinas/" + idSesionActual + "/gramos_comidos.json", String((int)round(gramosComidosSesion)));
    enviarDatoPUT("/historial_rutinas/" + idSesionActual + "/hora_fue_a_comer.json", "\"" + horaFueAComer + "\"");
  } else if (-disminucion >= CONSUMO_MIN_G) {
    // El peso subió y se mantuvo (por ejemplo, alguien agregó comida a mano): nueva referencia
    pesoReferenciaConsumo = pesoActual;
  }
}

// Publica la hora actual (segundos epoch) en /dispositivo/ultimo_reporte.
// La app la compara con la hora del teléfono para saber si el comedero está en línea.
void reportarLatido() {
  time_t ahoraEpoch = time(nullptr);
  if (ahoraEpoch > 1700000000) { // Solo si el reloj ya se sincronizó por NTP
    enviarDatoPUT("/dispositivo/ultimo_reporte.json", String((unsigned long)ahoraEpoch));
  }
}

// ==========================================
// 8. CONSULTAS DE RUTINAS, FIREBASE Y PRUEBAS POR SERIE
// ==========================================

// Evalúa cuánto alimento queda en el plato y solo dispensa si falta más que TOLERANCIA_FINAL_G
void solicitarDispensaConCompensacion(float gramosMeta, String origen) {
  float pesoEnPlato = balanza.wait_ready_timeout(200) ? leerPesoPlato() : 0.0f;
  float gramosFaltantes = gramosMeta - pesoEnPlato;

  Serial.printf("\n=== %s | Meta: %.1f g | En plato: %.1f g ===\n",
                origen.c_str(), gramosMeta, pesoEnPlato);

  if (gramosFaltantes <= TOLERANCIA_FINAL_G) {
    Serial.println("    El plato ya cumple con la racion. No se dispensa.\n");
  } else {
    Serial.printf("    Sirviendo diferencia: +%.1f g\n", gramosFaltantes);
    iniciarDispensa(gramosMeta, origen);
  }
}

// Consulta /dispositivo en Firebase (una sola petición) para ver si la app pidió servir o mandó un comando
void revisarOrdenDispensar() {
  String json = leerDatoGET("/dispositivo.json");
  if (json == "" || json == "null") return;

  JsonDocument doc;
  if (deserializeJson(doc, json)) return;

  // 1) Botón "Dispensar comida" de la app
  if (parsearBool(doc["dispensar_ahora"])) {
    enviarDatoPUT("/dispositivo/dispensar_ahora.json", "false"); // Apaga la bandera para evitar duplicados
    float gramosMeta = parsearFloat(doc["gramos_manual"]);
    if (gramosMeta <= 0.0f) {
      Serial.println(">> [App Manual] Cantidad invalida o en 0. No se dispensa.");
    } else {
      solicitarDispensaConCompensacion(gramosMeta, "App Manual");
    }
    return;
  }

  // 2) Comando de herramientas desde la app: {"id": "...", "texto": "t"}
  JsonVariant cmd = doc["comando"];
  if (cmd.is<JsonObject>()) {
    String id = cmd["id"] | "";
    String texto = cmd["texto"] | "";
    enviarDatoPUT("/dispositivo/comando.json", "null"); // Lo borra primero para no repetirlo
    if (texto.length() == 0) return;
    Serial.printf("\n>> [App] Comando recibido: %s\n", texto.c_str());
    String resp = ejecutarComando(texto, "App");
    Serial.println(">> " + resp + "\n");
    enviarDatoPUT("/dispositivo/respuesta.json",
                  "{\"id\":" + textoJson(id) + ",\"comando\":" + textoJson(texto) + ",\"texto\":" + textoJson(resp) + "}");
  }
}

// Evalúa una rutina individual del JSON contra la hora objetivo; también imprime diagnóstico si se solicita
bool evaluarRutinaIndividual(JsonObject rutina, const String& idRutina, const String& horaEvaluar,
                             bool esPruebaManual, bool soloListar) {
  bool activa = parsearBool(rutina["activa"]);
  String horaRaw = rutina["hora"] | "";
  String horaProgramada = normalizarHoraHHMM(horaRaw);
  float gramosMeta = parsearFloat(rutina["gramos"]);

  if (soloListar || esPruebaManual) {
    Serial.printf("   - [%s] hora='%s' (norm='%s') | gramos=%.1f | activa=%s\n",
                  idRutina.c_str(), horaRaw.c_str(), horaProgramada.c_str(),
                  gramosMeta, activa ? "SI" : "NO");
  }

  if (soloListar) return false;

  if (activa && horaProgramada == horaEvaluar && gramosMeta > 0.0f) {
    if (!esPruebaManual) ultimoMinutoDispensado = horaEvaluar;
    String origen = esPruebaManual ? ("Simulacion " + horaEvaluar) : ("Rutina " + horaEvaluar);
    solicitarDispensaConCompensacion(gramosMeta, origen);
    return true;
  }
  return false;
}

// Descarga /rutinas.json (como objeto o arreglo) y dispara la rutina que coincida con la hora actual o simulada
void comprobarHorariosFirebase(String horaSimulada, bool soloListar) {
  bool esPruebaManual = (horaSimulada.length() > 0);
  String horaEvaluar = esPruebaManual ? normalizarHoraHHMM(horaSimulada) : obtenerHoraMinuto();

  if (soloListar) {
    Serial.printf("\n--- DIAGNOSTICO /rutinas.json | Hora ESP32: %s | Ultimo disparado: '%s' ---\n",
                  obtenerHoraSegundos().c_str(), ultimoMinutoDispensado.c_str());
  } else {
    if (horaEvaluar == "") return;
    if (!esPruebaManual && horaEvaluar == ultimoMinutoDispensado) return;
  }

  String jsonRutinas = leerDatoGET("/rutinas.json");
  if (jsonRutinas == "" || jsonRutinas == "null") {
    if (soloListar || esPruebaManual) {
      Serial.println("   (Vacio o null en /rutinas.json)\n");
    }
    return;
  }

  if (soloListar) {
    Serial.printf("   JSON crudo: %s\n", jsonRutinas.c_str());
  }

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, jsonRutinas);
  if (err) {
    Serial.printf("!! [Rutinas] Error JSON: %s\n", err.c_str());
    return;
  }

  bool encontrada = false;

  // Soporta tanto mapas JSON ({ "rutina1": {...} }) como arreglos JSON ([ {...}, {...} ])
  if (doc.is<JsonObject>()) {
    for (JsonPair kv : doc.as<JsonObject>()) {
      if (!kv.value().is<JsonObject>()) continue;
      if (evaluarRutinaIndividual(kv.value().as<JsonObject>(), String(kv.key().c_str()),
                                  horaEvaluar, esPruebaManual, soloListar)) {
        encontrada = true;
        break;
      }
    }
  } else if (doc.is<JsonArray>()) {
    JsonArray arr = doc.as<JsonArray>();
    for (size_t i = 0; i < arr.size(); i++) {
      if (!arr[i].is<JsonObject>()) continue;
      if (evaluarRutinaIndividual(arr[i].as<JsonObject>(), String(i),
                                  horaEvaluar, esPruebaManual, soloListar)) {
        encontrada = true;
        break;
      }
    }
  } else if (soloListar || esPruebaManual) {
    Serial.println("   !! Formato inesperado en /rutinas.json (ni objeto ni arreglo).");
  }

  if (soloListar) {
    Serial.println();
  } else if (esPruebaManual && !encontrada) {
    Serial.printf(">> [Prueba] Ninguna rutina activa coincidio con %s.\n\n", horaEvaluar.c_str());
  }
}

// Muestra en el Monitor Serie un resumen de hora NTP, Wi-Fi, balanza y estado del dispensador
void mostrarEstadoSistema() {
  float pesoPlato = balanza.wait_ready_timeout(200) ? leerPesoPlato() : 0.0f;
  Serial.println("\n--- ESTADO DEL COMEDERO ---");
  Serial.printf("  Hora NTP ESP32: %s\n", obtenerFechaCompleta().c_str());
  Serial.printf("  Wi-Fi:          %s\n", (WiFi.status() == WL_CONNECTED) ? "CONECTADO" : "DESCONECTADO");
  Serial.printf("  Plato:          %.1f g (factorCalibracion = %.3f)\n", pesoPlato, factorCalibracion);
  Serial.printf("  Ultimo horario: '%s'\n", ultimoMinutoDispensado.c_str());
  Serial.printf("  Sesion actual:  '%s' | comido: %.1f g\n", idSesionActual.c_str(), gramosComidosSesion);
  Serial.printf("  Dispensador:    %s\n\n", (estadoDispensa == ESTADO_INACTIVO) ? "INACTIVO" : "ACTIVO");
}

// Ejecuta un comando (desde el Monitor Serie o desde la app) y devuelve un texto corto con el resultado.
// Comandos: <g> | m <g> | h HH:MM | r | t | c <g> | i | s
String ejecutarComando(String cmd, const String& via) {
  cmd.trim();
  if (cmd.length() == 0) return "";
  char letra = tolower(cmd.charAt(0));

  // 's' -> Parada manual
  if (cmd.equalsIgnoreCase("s")) {
    if (estadoDispensa != ESTADO_INACTIVO) {
      interrumpirSiActivo(("Parada manual (" + via + ")").c_str());
      return "Dispensador detenido.";
    }
    return "El dispensador ya estaba detenido.";
  }

  // 'i' -> Estado del sistema
  if (cmd.equalsIgnoreCase("i")) {
    mostrarEstadoSistema();
    float pesoPlato = balanza.wait_ready_timeout(200) ? leerPesoPlato() : 0.0f;
    char buf[160];
    snprintf(buf, sizeof(buf), "Plato: %.1f g | Factor: %.1f | Wi-Fi: %s | Hora: %s",
             pesoPlato, factorCalibracion, (WiFi.status() == WL_CONNECTED) ? "conectado" : "desconectado",
             obtenerHoraSegundos().c_str());
    return String(buf);
  }

  // 'r' -> Diagnóstico de /rutinas.json
  if (cmd.equalsIgnoreCase("r")) {
    comprobarHorariosFirebase("", true);
    return "Rutinas mostradas en el Monitor Serie.";
  }

  // 't' -> Tara (poner la balanza en cero con el plato vacío)
  if (cmd.equalsIgnoreCase("t")) {
    interrumpirSiActivo("Interrumpido para tara");
    Serial.println(">> Haciendo tara (sin peso en el plato)...");
    balanza.tare(20);
    enviarDatoPUT("/dispositivo/peso_actual_plato.json", "0");
    if (pesoReferenciaConsumo >= 0.0f) pesoReferenciaConsumo = 0.0f; // El plato queda vacío como nueva referencia
    ultimaLecturaReposo = -1.0f;
    return "Balanza en cero (tara lista).";
  }

  // 'c <g>' -> Recalibra con una masa conocida en el plato y guarda el factor en memoria
  if (letra == 'c') {
    interrumpirSiActivo("Interrumpido para calibracion");
    float pesoConocido = cmd.substring(1).toFloat();
    if (pesoConocido <= 0.0f) return "Formato invalido. Ejemplo: c 100";
    double lecturaNeta = balanza.get_value(15);
    if (fabs(lecturaNeta) < 1.0) return "No se detecta peso en el plato. Pon el objeto y vuelve a intentar.";
    factorCalibracion = lecturaNeta / pesoConocido;
    balanza.set_scale(factorCalibracion);
    memoria.putFloat("factor", factorCalibracion);   // Queda guardado aunque se reinicie la placa
    enviarDatoPUT("/dispositivo/factor_calibracion.json", String(factorCalibracion, 3));
    pesoReferenciaConsumo = -1.0f; // La escala cambió: se descarta la referencia de consumo
    ultimaLecturaReposo = -1.0f;
    char buf[140];
    snprintf(buf, sizeof(buf), "Calibrado y guardado. Factor = %.3f | Peso actual: %.1f g",
             factorCalibracion, leerPeso(10));
    return String(buf);
  }

  // 'h HH:MM' -> Simula una hora para probar las rutinas guardadas en Firebase
  if (letra == 'h') {
    if (estadoDispensa != ESTADO_INACTIVO) return "Deten la dispensa primero antes de simular una rutina.";
    int hh = -1, mm = -1;
    const char* args = cmd.c_str() + 1;
    if (sscanf(args, "%d:%d", &hh, &mm) != 2) sscanf(args, "%d %d", &hh, &mm);
    if (hh < 0 || hh > 23 || mm < 0 || mm > 59) return "Formato invalido. Ejemplo: h 07:00";
    char horaBuf[6];
    snprintf(horaBuf, sizeof(horaBuf), "%02d:%02d", hh, mm);
    Serial.printf(">> Simulando horario %s contra Firebase...\n", horaBuf);
    comprobarHorariosFirebase(String(horaBuf), false);
    return (estadoDispensa != ESTADO_INACTIVO)
           ? "Probando el horario de las " + String(horaBuf) + ": sirviendo."
           : "Horario " + String(horaBuf) + ": no se sirvio (no hay rutina activa a esa hora o el plato ya estaba lleno).";
  }

  // 'm <g>' -> Dispensa hasta una meta total en el plato
  if (letra == 'm') {
    if (estadoDispensa != ESTADO_INACTIVO) return "Ya hay una dispensa en curso.";
    float gramosMeta = cmd.substring(1).toFloat();
    if (gramosMeta <= 0.0f) return "Formato invalido. Ejemplo: m 30";
    solicitarDispensaConCompensacion(gramosMeta, via + " Meta");
    return (estadoDispensa != ESTADO_INACTIVO)
           ? "Sirviendo hasta " + String(gramosMeta, 0) + " g en el plato."
           : "El plato ya tiene esa cantidad. No se sirvio.";
  }

  // '<g>' -> Número suelto: agrega esa cantidad a lo que ya hay en el plato
  float gramos = cmd.toFloat();
  if (gramos > 0.0f) {
    if (estadoDispensa != ESTADO_INACTIVO) return "Ya hay una dispensa en curso.";
    float pesoActual = balanza.wait_ready_timeout(200) ? leerPesoPlato() : 0.0f;
    iniciarDispensa(pesoActual + gramos, via + " Directo");
    return "Agregando " + String(gramos, 0) + " g a lo que hay en el plato.";
  }
  return "Comando no reconocido. Usa: <g> | m <g> | h HH:MM | r | t | c <g> | i | s";
}

// Lee un comando del Monitor Serie y muestra el resultado
void leerComandosSerie() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  String resp = ejecutarComando(cmd, "Serial");
  if (resp.length()) Serial.println(">> " + resp + "\n");
}

// Escapa comillas y barras para poder meter un texto dentro de un JSON
String textoJson(const String& t) {
  String out = "\"";
  for (unsigned int i = 0; i < t.length(); i++) {
    char ch = t.charAt(i);
    if (ch == '"' || ch == '\\') out += '\\';
    if (ch >= 32) out += ch;
  }
  return out + "\"";
}

// ==========================================
// 9. SETUP Y LOOP PRINCIPAL
// ==========================================

// Inicializa periféricos (Serial, servo, HX711), conecta Wi-Fi/NTP y publica el estado inicial
void setup() {
  // Lo primero: pin del servo en BAJO para que no reciba pulsos mientras arranca la placa
  pinMode(SERVO_DISPENSADOR_PIN, OUTPUT);
  digitalWrite(SERVO_DISPENSADOR_PIN, LOW);

  Serial.begin(115200);
  Serial.setTimeout(30); // Timeout corto para evitar bloqueos al leer comandos sin salto de línea
  delay(1500);           // Da tiempo a que abra el monitor serie (USB nativo del S3)

  // 1. Reservar un timer PWM para el servo dispensador
  ESP32PWM::allocateTimer(0);

  // 2. Configurar servo dispensador: sin señal al arrancar para que no gire solo
  servoDispensador.setPeriodHertz(50);
  apagarServo();

  // 3. Inicializar celda de carga HX711 y hacer tara con el plato vacío
  balanza.begin(DT_PIN, SCK_PIN);
  memoria.begin("michipass", false);
  factorCalibracion = memoria.getFloat("factor", factorCalibracion); // Usa el último factor calibrado, si hay
  Serial.printf("Factor de calibracion: %.3f\n", factorCalibracion);
  Serial.println("No pongas peso en la balanza (solo el plato vacio)...");
  delay(2000);
  balanza.set_scale(factorCalibracion);
  balanza.tare(20);

  // 4. Conectar a la red Wi-Fi con reconexión automática habilitada
  Serial.print("Conectando a Wi-Fi");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\n¡Wi-Fi conectado!");

  // 5. Sincronizar reloj interno vía NTP con 3 servidores de respaldo
  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer1, ntpServer2, ntpServer3);
  Serial.print("Sincronizando reloj NTP");
  struct tm timeinfo;
  bool ntpOk = false;
  for (int i = 0; i < 12; i++) {
    if (getLocalTime(&timeinfo, 500)) {
      ntpOk = true;
      break;
    }
    Serial.print(".");
  }
  if (ntpOk) {
    Serial.printf("\n¡Reloj NTP listo! Hora ESP32: %02d:%02d:%02d\n",
                  timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
  } else {
    Serial.println("\n!! Aviso: NTP aun sincronizando en segundo plano.");
  }

  // 6. Publicar estado inicial del comedero en Firebase RTDB
  enviarDatoPUT("/dispositivo/estado_wifi.json", "true");
  enviarDatoPUT("/dispositivo/peso_actual_plato.json", "0");
  enviarDatoPUT("/dispositivo/tolva_baja.json", "false");
  reportarLatido();

  // Descarta órdenes viejas: si quedó "dispensar_ahora = true" de una prueba anterior,
  // el comedero no debe servir solo al encender. También evita repetir la rutina del minuto actual.
  enviarDatoPUT("/dispositivo/dispensar_ahora.json", "false");
  enviarDatoPUT("/dispositivo/comando.json", "null");
  enviarDatoPUT("/dispositivo/factor_calibracion.json", String(factorCalibracion, 3));
  ultimoMinutoDispensado = obtenerHoraMinuto();

  Serial.println("\n=== MICHI PASS LISTO (ESP32-S3 | BALANZA + DISPENSADOR + FIREBASE) ===");
  Serial.println("Comandos: [<g>] directo | [m <g>] meta | [h HH:MM] probar rutina | [r] ver rutinas | [t] tara | [c <g>] cal | [i] info | [s] parar\n");

  // 7. Imprimir en arranque las rutinas vigentes en Firebase
  comprobarHorariosFirebase("", true);
}

// Bucle principal no bloqueante: prioriza control local y consulta Firebase solo en reposo
void loop() {
  leerComandosSerie();
  actualizarDispensa();

  if (estadoDispensa == ESTADO_INACTIVO) {
    unsigned long ahora = millis();

    // Cada 3 s: revisa si la app móvil solicitó una dispensación manual
    if (ahora - ultimoChequeoManual >= 3000) {
      ultimoChequeoManual = ahora;
      revisarOrdenDispensar();
      if (estadoDispensa != ESTADO_INACTIVO) return;
    }

    // Cada 5 s: revisa si alguna rutina activa en Firebase coincide con la hora actual
    if (ahora - ultimoChequeoHorarios >= 5000) {
      ultimoChequeoHorarios = ahora;
      comprobarHorariosFirebase("", false);
      if (estadoDispensa != ESTADO_INACTIVO) return;
    }

    // Cada 5 s: reporta peso en reposo, estima consumo y sincroniza con Firebase
    if (ahora - ultimoEnvioPeso >= 5000) {
      ultimoEnvioPeso = ahora;
      if (balanza.is_ready()) {
        float peso = leerPeso(5);
        if (peso < 0.0f) peso = 0.0f;
        Serial.printf("[%s] Peso: %.1f g\n", obtenerHoraSegundos().c_str(), peso);
        enviarDatoPUT("/dispositivo/peso_actual_plato.json", String((int)round(peso)));
        actualizarConsumo(peso);
      }
      reportarLatido();
    }
  }
}
