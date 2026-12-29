/*
 * ============================================================================
 * COMEDERO AUTOMÁTICO INTELIGENTE PARA MASCOTAS (ESP32)
 * ============================================================================
 * Funcionalidades principales:
 *  1. Dosificación por peso en tiempo real (HX711) con corte dinámico según
 *     tasa de flujo (g/s) y compensación de caída en vuelo + anti-sobrepaso.
 *  2. Control de acceso por RFID/NFC (MFRC522): abre compuertas solo al tag
 *     autorizado y pausa/reanuda de forma segura si detecta un tag intruso.
 *  3. Integración con Firebase RTDB:
 *       - /dispositivo/*       -> Estado Wi-Fi, peso en plato, alerta tolva y orden manual.
 *       - /rutinas.json        -> Horarios programados desde la app móvil.
 *       - /logs.json           -> Registro histórico de accesos y dispensaciones.
 *       - /historial_rutinas/* -> Seguimiento de gramos servidos vs. comidos por sesión.
 *  4. Sincronización de hora real vía NTP (GMT-6, El Salvador).
 *  5. Consola de pruebas y diagnóstico por Monitor Serie (115200 baudios).
 * ============================================================================
 */

// --- Librerías estándar, conectividad y parseo JSON ---
#include <Arduino.h>       // Funciones base de Arduino para ESP32
#include <WiFi.h>          // Conexión a red Wi-Fi 2.4 GHz
#include <HTTPClient.h>    // Peticiones REST (GET, PUT, POST) hacia Firebase RTDB
#include <ArduinoJson.h>   // Deserialización del JSON de /rutinas.json
#include "time.h"          // Manejo de reloj interno sincronizado por NTP

// --- Librerías de periféricos de hardware ---
#include <SPI.h>           // Bus SPI para comunicación con el lector MFRC522
#include <MFRC522.h>       // Controlador del módulo RFID/NFC 13.56 MHz
#include <ESP32Servo.h>    // Control PWM de los 3 servomotores con timers dedicados
#include "HX711.h"         // Lectura del amplificador de celda de carga de 24 bits

// ==========================================
// 1. CONFIGURACIÓN WI-FI, FIREBASE Y RELOJ
// ==========================================
const char* ssid          = "Tallertest";                                      // Nombre de la red Wi-Fi (2.4 GHz)
const char* password      = "12345678";                                        // Contraseña de la red Wi-Fi
const String firebaseUrl  = "https://comedero-para-gatos-dc54a-default-rtdb.firebaseio.com";  // URL base de Firebase RTDB (SIN '/' al final)

// Servidores NTP redundantes para sincronizar fecha y hora real por internet
const char* ntpServer1    = "pool.ntp.org";
const char* ntpServer2    = "time.nist.gov";
const char* ntpServer3    = "time.google.com";
const long gmtOffset_sec      = -6 * 3600; // Desfase horario GMT-6 (El Salvador) en segundos
const int  daylightOffset_sec = 0;         // Sin horario de verano

// ==========================================
// 2. DEFINICIÓN DE PINES Y PARÁMETROS HARDWARE
// ==========================================
// --- Balanza HX711 ---
#define DT_PIN                16    // Pin de datos (DOUT) del módulo HX711
#define SCK_PIN               17    // Pin de reloj (PD_SCK) del módulo HX711

// --- Servo Dispensador (360° rotación continua, solo giro de dispensado) ---
// Usa GPIO 25 para evitar conflicto con GPIO 18 (pin SCK del bus SPI del MFRC522)
#define SERVO_DISPENSADOR_PIN 25    // Pin PWM de señal del servo dosificador (MG995 360°)
#define SERVO_FEED_US         400   // Pulso PWM (us) de giro continuo hacia adelante a máxima potencia

// --- Lector RFID / NFC (Bus VSPI por defecto: SCK=18, MISO=19, MOSI=23) ---
#define RFID_SS_PIN           5     // Pin SDA / Slave Select del módulo MFRC522
#define RFID_RST_PIN          22    // Pin Reset del módulo MFRC522

// --- Servos de Compuertas (SG92R derecha e izquierda) ---
#define SERVO_TAPA_R_PIN      13    // Pin PWM del microservo de la compuerta derecha
#define SERVO_TAPA_L_PIN      14    // Pin PWM del microservo de la compuerta izquierda

// --- Ángulos físicos y temporización de compuertas ---
const int ANGULO_CERRADO_R                     = 10;   // Posición cerrada (°) de la compuerta derecha
const int ANGULO_ABIERTO_R                     = 170;  // Posición abierta (°) de la compuerta derecha
const int ANGULO_CERRADO_L                     = 180;  // Posición cerrada (°) de la compuerta izquierda
const int ANGULO_ABIERTO_L                     = 10;   // Posición abierta (°) de la compuerta izquierda
const unsigned long MARGEN_APERTURA_COMPUERTA  = 1000; // Espera (ms) tras abrir compuertas antes de activar el dispensador
const unsigned long TIEMPO_CIERRE_MS           = 1500; // Tiempo (ms) sin detectar tag antes de cerrar o liberar bloqueo
const unsigned long INTERVALO_LECTURA_RFID_MS  = 80;   // Frecuencia (ms) de escaneo no bloqueante del lector NFC

// --- Credencial del tag autorizado ---
const byte UID_AUTORIZADO_LEN                  = 4;                            // Longitud en bytes del UID válido
const byte UID_AUTORIZADO[UID_AUTORIZADO_LEN]  = { 0x21, 0x12, 0xD5, 0x1D };  // UID hexadecimal de la mascota autorizada

// --- Seguridad por tiempo sin flujo / tolva vacía ---
const unsigned long TIMEOUT_GLOBAL_MS          = 30000; // Límite máximo total (ms) de una dispensa (30 s)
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
const float FACTOR_VUELO_S                     = 0.65;  // Tiempo efectivo de vuelo (s) entre salida del rotor y lectura en plato
const float CAIDA_MIN_G                        = 2.5;   // Margen mínimo de frenado (g) incluso con flujo muy lento
const float CAIDA_MAX_G                        = 12.0;  // Tope de vuelo estimado (g) para no cortar prematuramente en ráfagas
const float MIN_PESO_CORTE_G                   = 2.0;   // Avance mínimo (g) en el tramo antes de habilitar el corte predictivo

// --- Variables de seguimiento de consumo por sesión (Dashboard /historial_rutinas) ---
String idSesionActual     = "";   // Clave única (YYYY-MM-DD_HH-MM-SS) de la última comida servida
float gramosComidosSesion = 0.0f; // Acumulado de gramos consumidos por la mascota en la sesión vigente
float pesoAntesDeComer    = 0.0f; // Peso medido justo cuando el gato autorizado abre la compuerta
String horaInicioVisita   = "";   // Hora (HH:MM) en que inició la visita actual de la mascota

// ==========================================
// 3. OBJETOS Y VARIABLES DE ESTADO
// ==========================================
// Instancias de controladores de hardware
HX711   balanza;
MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);
Servo   servoDispensador;
Servo   servoTapaR;
Servo   servoTapaL;

// Máquina de estados no bloqueante para el proceso de dispensación
enum EstadoDispensa {
  ESTADO_INACTIVO,           // Comedero en reposo esperando órdenes o rutinas
  ESTADO_ABRIENDO_COMPUERTA, // Compuertas recién abiertas; esperando MARGEN_APERTURA_COMPUERTA
  ESTADO_DISPENSANDO,        // Motor girando en continuo mientras evalúa flujo y corte dinámico
  ESTADO_ESPERA_CAIDA        // Motor detenido; esperando TIEMPO_CAIDA_MS para validar peso estable
};

EstadoDispensa estadoDispensa = ESTADO_INACTIVO; // Estado actual de la máquina de dispensación

// --- Control de peso basado en meta total absoluta del plato ---
// Trabajar con la meta total del plato evita servir de más si se pausa y reanuda por un intruso NFC
float  pesoBaseSesion      = 0.0f;     // Peso que había en el plato al iniciar la orden (para calcular lo agregado real)
float  pesoMetaTotal       = 0.0f;     // Peso total objetivo que debe haber en el plato al finalizar
float  pesoInicialTramo    = 0.0f;     // Peso crudo al arrancar el tramo actual de giro
float  ultimoPesoAvance    = 0.0f;     // Mayor incremento válido registrado en el tramo actual (control sin flujo)
float  pesoAnterior        = 0.0f;     // Lectura previa del HX711 para detectar y filtrar picos aislados (>12 g)
String origenDispensa      = "Manual"; // Etiqueta de origen para logs ("App Manual", "Rutina HH:MM", "Serial...", etc.)
bool   pesoBaseRegistrado  = false;    // True si pesoBaseSesion es válido para calcular los gramos agregados al detener
bool   esReanudacionActual = false;    // True si la dispensa activa proviene de una pausa por tag no autorizado

// --- Buffer circular para cálculo dinámico de flujo (g/s) ---
float         historialPeso[VENTANA_FLUJO];   // Últimas lecturas válidas de peso
unsigned long historialTiempo[VENTANA_FLUJO]; // Marcas millis() correspondientes a cada lectura
int           indiceHistorial   = 0;          // Posición de escritura actual en el buffer circular
int           muestrasHistorial = 0;          // Cantidad de muestras válidas almacenadas (0 a VENTANA_FLUJO)

// --- Variables para pausar y reanudar ante tag no autorizado ---
bool   dispensaPausadaPorIntruso = false; // Indica que hay una dispensa en espera hasta que se aleje el intruso
float  pesoMetaTotalPendiente    = 0.0f;  // Meta total guardada para retomar tras liberar el bloqueo NFC
String origenPendiente           = "";    // Origen de la dispensa pausada para conservarlo en el log

// --- Temporizadores internos de dispensación ---
unsigned long inicioDispensa     = 0; // Marca millis() de inicio global (para TIMEOUT_GLOBAL_MS)
unsigned long tiempoUltimoAvance = 0; // Marca millis() del último aumento válido (para TIMEOUT_SIN_FLUJO_MS)
unsigned long marcaTiempoFase    = 0; // Marca millis() de entrada al estado actual (apertura o espera de caída)

// --- Control de estado de compuertas y lector RFID ---
bool          tapaAbierta                 = false; // True si las compuertas están físicamente abiertas
bool          tagAutorizadoPresente       = false; // True mientras el tag válido siga dentro de TIEMPO_CIERRE_MS
bool          tagNoAutorizadoPresente     = false; // True mientras exista bloqueo activo por tag no autorizado
unsigned long ultimaLecturaRFID           = 0;     // Última consulta periódica al MFRC522
unsigned long ultimaDeteccionAutorizada   = 0;     // Último instante en que se leyó el tag autorizado
unsigned long ultimaDeteccionNoAutorizada = 0;     // Último instante en que se leyó un tag intruso

// --- Temporizadores de sincronización con Firebase ---
unsigned long ultimoChequeoManual   = 0;  // Última consulta a /dispositivo/dispensar_ahora.json (cada 3 s)
unsigned long ultimoChequeoHorarios = 0;  // Última consulta a /rutinas.json (cada 5 s)
unsigned long ultimoEnvioPeso       = 0;  // Último reporte de peso en reposo (cada 5 s)
String        ultimoMinutoDispensado = ""; // Guarda "HH:MM" para no disparar la misma rutina dos veces en el mismo minuto

// --- Prototipos adelantados (permiten llamadas cruzadas entre módulos antes de su definición) ---
float leerPesoPlato();
float leerCrudoMediana3();
void  iniciarDispensa(float metaTotalObjetivo, String origen, bool esReanudacion = false);
void  pausarDispensaPorIntruso();
void  detenerServo(const char* motivo, bool cerrarInmediato = false, bool esAlertaTolva = false, bool registrarLog = true, bool esperarCaida = false);
void  comprobarHorariosFirebase(String horaSimulada = "", bool soloListar = false);

// ==========================================
// 4. FUNCIONES DE FIREBASE Y RELOJ NTP
// ==========================================

// Realiza una petición HTTP GET a una ruta de Firebase RTDB y devuelve el cuerpo si responde 200 OK
String leerDatoGET(String ruta) {
  if (WiFi.status() != WL_CONNECTED) return "";
  HTTPClient http;
  http.setTimeout(4000);
  http.begin(firebaseUrl + ruta);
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
  http.setTimeout(4000);
  http.begin(firebaseUrl + ruta);
  http.addHeader("Content-Type", "application/json");
  http.PUT(valorJson);
  http.end();
}

// Inserta un nuevo registro con clave autogenerada en Firebase RTDB (usado para /logs.json)
void enviarDatoPOST(String ruta, String valorJson) {
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  http.setTimeout(4000);
  http.begin(firebaseUrl + ruta);
  http.addHeader("Content-Type", "application/json");
  http.POST(valorJson);
  http.end();
}

// Devuelve la hora local actual en formato "HH:MM" (usado para comparar contra rutinas y registrar visitas)
String obtenerHoraMinuto() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return "";
  char buffer[6];
  strftime(buffer, sizeof(buffer), "%H:%M", &timeinfo);
  return String(buffer);
}

// Devuelve la hora local con segundos "HH:MM:SS" para telemetría y diagnóstico en Serial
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
  if (!getLocalTime(&timeinfo, 50)) return "2026-11-28 00:00:00";
  char buffer[25];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &timeinfo);
  return String(buffer);
}

// Genera un identificador seguro para claves de Firebase "YYYY-MM-DD_HH-MM-SS" (sin espacios ni ':')
String obtenerIdSesion() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return String(millis());
  char buffer[25];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d_%H-%M-%S", &timeinfo);
  return String(buffer);
}

// Normaliza formatos como "7:5", "07:05" o "07:05:00" al estándar "HH:MM" para evitar fallos de comparación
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
// 5. FUNCIONES DE COMPUERTAS Y RFID / NFC
// ==========================================

// Abre ambas compuertas simultáneamente solo si actualmente están cerradas
void abrirCompuertas() {
  if (tapaAbierta) return;
  servoTapaR.write(ANGULO_ABIERTO_R);
  servoTapaL.write(ANGULO_ABIERTO_L);
  tapaAbierta = true;
  Serial.println(">> Compuertas ABIERTAS (R y L).");
}

// Cierra ambas compuertas simultáneamente solo si actualmente están abiertas
void cerrarCompuertas() {
  if (!tapaAbierta) return;
  servoTapaR.write(ANGULO_CERRADO_R);
  servoTapaL.write(ANGULO_CERRADO_L);
  tapaAbierta = false;
  Serial.println(">> Compuertas CERRADAS (R y L).");
}

// Posiciona los servos en estado cerrado al encender el equipo sin depender del valor previo de tapaAbierta
void inicializarCompuertasCerradas() {
  servoTapaR.write(ANGULO_CERRADO_R);
  servoTapaL.write(ANGULO_CERRADO_L);
  tapaAbierta = false;
}

// Consulta la antena del MFRC522 usando comando WUPA para detectar tanto tags nuevos como tags quietos en HALT
bool detectarTarjeta() {
  byte bufferATQA[2];
  byte bufferSize = sizeof(bufferATQA);

  // Reinicia registros de modulación RF para garantizar estabilidad entre lecturas consecutivas
  rfid.PCD_WriteRegister(MFRC522::TxModeReg, 0x00);
  rfid.PCD_WriteRegister(MFRC522::RxModeReg, 0x00);
  rfid.PCD_WriteRegister(MFRC522::ModWidthReg, 0x26);

  MFRC522::StatusCode status = rfid.PICC_WakeupA(bufferATQA, &bufferSize);
  if (status != MFRC522::STATUS_OK && status != MFRC522::STATUS_COLLISION) {
    return false;
  }
  return rfid.PICC_ReadCardSerial();
}

// Compara byte a byte el UID leído por el MFRC522 contra el arreglo constante UID_AUTORIZADO
bool esTagAutorizado() {
  if (rfid.uid.size != UID_AUTORIZADO_LEN) return false;
  for (byte i = 0; i < UID_AUTORIZADO_LEN; i++) {
    if (rfid.uid.uidByte[i] != UID_AUTORIZADO[i]) return false;
  }
  return true;
}

// Imprime en el Monitor Serie el UID detectado en formato hexadecimal
void imprimirUID() {
  Serial.print("UID:");
  for (byte i = 0; i < rfid.uid.size; i++) {
    Serial.print(rfid.uid.uidByte[i] < 0x10 ? " 0" : " ");
    Serial.print(rfid.uid.uidByte[i], HEX);
  }
  Serial.println();
}

// Gestiona el cierre temporizado de compuertas, el cálculo de consumo de la mascota y la reanudación tras intruso
void actualizarCompuertas(unsigned long ahora) {
  // 1. Si el tag autorizado se alejó por más de TIEMPO_CIERRE_MS, finaliza la visita y calcula lo comido
  if (tagAutorizadoPresente && (ahora - ultimaDeteccionAutorizada >= TIEMPO_CIERRE_MS)) {
    tagAutorizadoPresente = false;
    Serial.println(">> Tag autorizado alejado.");

    if (idSesionActual != "" && balanza.wait_ready_timeout(200)) {
      float pesoDespues = leerPesoPlato();
      float comido = pesoAntesDeComer - pesoDespues;

      // Solo actualiza el dashboard si el consumo supera 1.0 g (filtra vibraciones)
      if (comido >= 1.0f) {
        gramosComidosSesion += comido;
        Serial.printf(">> El gato comio %.1f g (Total en rutina: %.1f g)\n", comido, gramosComidosSesion);
        enviarDatoPUT("/historial_rutinas/" + idSesionActual + "/gramos_comidos.json", String((int)round(gramosComidosSesion)));
        enviarDatoPUT("/historial_rutinas/" + idSesionActual + "/hora_fue_a_comer.json", "\"" + horaInicioVisita + "\"");
      }
    }
  }

  // 2. Si el tag no autorizado se alejó, levanta el bloqueo y reanuda cualquier dispensa pausada
  if (tagNoAutorizadoPresente && (ahora - ultimaDeteccionNoAutorizada >= TIEMPO_CIERRE_MS)) {
    tagNoAutorizadoPresente = false;
    Serial.println(">> Tag no autorizado alejado. Bloqueo liberado.");

    if (dispensaPausadaPorIntruso) {
      dispensaPausadaPorIntruso = false;
      Serial.printf(">> Reanudando verificacion de dispensa pausada (meta total plato: %.1f g)...\n",
                    pesoMetaTotalPendiente);
      iniciarDispensa(pesoMetaTotalPendiente, origenPendiente, true);
    }
  }

  // 3. Regla de estado físico: abiertas solo si no hay intruso y (está la mascota válida o se está dispensando)
  bool debeEstarAbierta = !tagNoAutorizadoPresente &&
                          (tagAutorizadoPresente || estadoDispensa != ESTADO_INACTIVO);

  if (debeEstarAbierta && !tapaAbierta) {
    abrirCompuertas();
  } else if (!debeEstarAbierta && tapaAbierta) {
    cerrarCompuertas();
  }
}

// Escanea el lector NFC cada INTERVALO_LECTURA_RFID_MS, registra visitas autorizadas o bloquea intrusos
void actualizarRFID() {
  unsigned long ahora = millis();

  if (ahora - ultimaLecturaRFID >= INTERVALO_LECTURA_RFID_MS) {
    ultimaLecturaRFID = ahora;

    if (detectarTarjeta()) {
      if (esTagAutorizado()) {
        ultimaDeteccionAutorizada = ahora;
        bool esNuevaVisita = !tagAutorizadoPresente;

        tagAutorizadoPresente = true;
        tagNoAutorizadoPresente = false;

        // Al iniciar una nueva visita: abre de inmediato, toma peso base de consumo y registra log en Firebase
        if (esNuevaVisita) {
          imprimirUID();
          Serial.println(">> NFC AUTORIZADO -> Acceso permitido.");
          abrirCompuertas();

          pesoAntesDeComer = balanza.wait_ready_timeout(200) ? leerPesoPlato() : 0.0f;
          horaInicioVisita = obtenerHoraMinuto();

          String fecha = obtenerFechaCompleta();
          String logJson = "{\"tipo\":\"acceso_nfc\",\"detalle\":\"Tapa abierta - Gato detectado\",\"timestamp\":\"" + fecha + "\"}";
          enviarDatoPOST("/logs.json", logJson);
          ultimaDeteccionAutorizada = millis(); // Refresca el temporizador tras el tiempo usado por el POST HTTP
        }
      } else {
        // Tag intruso: activa bloqueo, cierra compuertas y pausa la dispensa si estaba en marcha
        ultimaDeteccionNoAutorizada = ahora;
        if (!tagNoAutorizadoPresente) {
          imprimirUID();
          Serial.println("!! NFC NO AUTORIZADO -> Compuertas y dispensa BLOQUEADAS.");
        }
        tagNoAutorizadoPresente = true;
        tagAutorizadoPresente = false;

        if (estadoDispensa != ESTADO_INACTIVO) {
          pausarDispensaPorIntruso();
        }
      }

      // Pone la tarjeta en estado HALT y detiene cifrado para liberar el lector hasta el siguiente ciclo
      rfid.PICC_HaltA();
      rfid.PCD_StopCrypto1();
    }
  }

  actualizarCompuertas(millis());
}

// ==========================================
// 6. FUNCIONES DE BALANZA, FLUJO DINÁMICO Y MOTOR
// ==========================================

// Anula a 0.0 g cualquier valor dentro de [-umbral, +umbral] para ocultar deriva térmica o ruido
float aplicarZonaMuerta(float valor, float umbral = ZONA_MUERTA_PLATO) {
  return (fabs(valor) < umbral) ? 0.0f : valor;
}

// Promedia 'muestras' lecturas del HX711 y aplica la zona muerta de plato en reposo
float leerPeso(int muestras) {
  return aplicarZonaMuerta(balanza.get_units(muestras), ZONA_MUERTA_PLATO);
}

// Toma 3 lecturas consecutivas y retorna su mediana (valor central) para descartar picos eléctricos aislados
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

// Enciende el servo dispensador conectando su señal PWM y enviando el pulso de giro continuo hacia adelante
void arrancarMotorDispensador() {
  servoDispensador.attach(SERVO_DISPENSADOR_PIN, 300, 2500);
  servoDispensador.writeMicroseconds(SERVO_FEED_US);
}

// Reinicia el buffer circular de cálculo de flujo antes de cada arranque de motor
void reiniciarVentanaFlujo() {
  indiceHistorial = 0;
  muestrasHistorial = 0;
}

// Inserta una nueva pareja (peso, tiempo) en el buffer circular de tamaño VENTANA_FLUJO
void registrarMuestraFlujo(float pesoActual, unsigned long ahora) {
  historialPeso[indiceHistorial] = pesoActual;
  historialTiempo[indiceHistorial] = ahora;
  indiceHistorial = (indiceHistorial + 1) % VENTANA_FLUJO;
  if (muestrasHistorial < VENTANA_FLUJO) {
    muestrasHistorial++;
  }
}

// Calcula la tasa instantánea de caída (g/s) comparando la muestra más reciente con la más antigua de la ventana
float calcularFlujoGs() {
  if (muestrasHistorial < 2) return 0.0f;

  int idxMasReciente = (indiceHistorial - 1 + VENTANA_FLUJO) % VENTANA_FLUJO;
  int idxMasAntiguo  = (muestrasHistorial < VENTANA_FLUJO) ? 0 : indiceHistorial;

  unsigned long dtMs = historialTiempo[idxMasReciente] - historialTiempo[idxMasAntiguo];
  if (dtMs < 20) return 0.0f; // Evita divisiones con intervalos demasiado pequeños

  float dw = historialPeso[idxMasReciente] - historialPeso[idxMasAntiguo];
  if (dw <= 0.0f) return 0.0f;

  return (dw * 1000.0f) / (float)dtMs;
}

// Proyecta cuántos gramos caerán tras frenar el servo según el flujo actual, acotado entre [CAIDA_MIN_G, CAIDA_MAX_G]
float estimarCaidaEnVuelo(float flujoGs) {
  float estimada = flujoGs * FACTOR_VUELO_S;
  return constrain(estimada, CAIDA_MIN_G, CAIDA_MAX_G);
}

// Evalúa el peso real en el plato antes de mover el motor; si aún falta comida, inicia el giro continuo
void iniciarGiroDispensador(unsigned long ahora, bool evaluarAntiSobrepaso) {
  float pesoActualCrudo = leerCrudoMediana3();
  float pesoActualLimpio = aplicarZonaMuerta(pesoActualCrudo, ZONA_MUERTA_PLATO);
  if (pesoActualLimpio < 0.0f) pesoActualLimpio = 0.0f;

  float faltanteReal = pesoMetaTotal - pesoActualLimpio;

  // Si la comida que cayó durante una pausa NFC ya completó la meta, detiene y registra sin girar de nuevo
  if (faltanteReal <= TOLERANCIA_FINAL_G) {
    detenerServo("Meta ya alcanzada en el plato (sin nuevo giro)", false, false, true, false);
    return;
  }

  // En reanudaciones, si falta menos de medio bache, evita un sobrepaso fuerte
  if (evaluarAntiSobrepaso && faltanteReal <= UMBRAL_MIN_REARRANQUE_G) {
    detenerServo("Racion completada tras pausa (evitado sobrepaso por bache minimo)", false, false, true, false);
    return;
  }

  pesoInicialTramo = pesoActualCrudo;
  ultimoPesoAvance = 0.0f;
  pesoAnterior = pesoActualCrudo;
  reiniciarVentanaFlujo();

  tiempoUltimoAvance = ahora;
  marcaTiempoFase = ahora;
  estadoDispensa = ESTADO_DISPENSANDO;
  arrancarMotorDispensador();

  Serial.printf("   -> Dispensando rapido (en plato: %.1f g | faltan: +%.1f g | meta total: %.1f g)...\n",
                pesoActualLimpio, faltanteReal, pesoMetaTotal);
}

// ==========================================
// 7. CONTROL DE DISPENSA, PAUSA Y FIREBASE
// ==========================================

// Detiene el motor y cierra compuertas de inmediato ante un intruso NFC, guardando la meta total para reanudar luego
void pausarDispensaPorIntruso() {
  servoDispensador.detach();
  estadoDispensa = ESTADO_INACTIVO;
  cerrarCompuertas();

  pesoMetaTotalPendiente = pesoMetaTotal;
  origenPendiente = origenDispensa;
  dispensaPausadaPorIntruso = true;

  Serial.printf(">> PAUSADO POR SEGURIDAD: Motor detenido y compuertas cerradas (meta total %.1f g se recalculara al reanudar)\n",
                pesoMetaTotalPendiente);
}

// Finaliza la dispensación, mide el peso estabilizado, cierra compuertas y reporta resultados/alertas a Firebase
void detenerServo(const char* motivo, bool cerrarInmediato, bool esAlertaTolva, bool registrarLog, bool esperarCaida) {
  servoDispensador.detach();
  estadoDispensa = ESTADO_INACTIVO;
  esReanudacionActual = false;
  Serial.printf(">> DETENIDO: %s\n", motivo);

  if (cerrarInmediato) {
    cerrarCompuertas();
  }

  if (esperarCaida) {
    delay(TIEMPO_CAIDA_MS);
  }

  float pesoAgregado = 0.0f;
  float pesoTotalLimpio = 0.0f;

  // Espera hasta 250 ms a que el HX711 tenga muestra lista para asegurar datos reales hacia Firebase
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

  // Cierra compuertas al terminar, salvo que el gato autorizado esté presente comiendo
  if (!tagAutorizadoPresente) {
    cerrarCompuertas();
  }

  // Actualiza alerta de tolva o crea los registros de dispensación y nueva sesión de consumo en Firebase
  if (esAlertaTolva) {
    enviarDatoPUT("/dispositivo/tolva_baja.json", "true");
  } else if (registrarLog) {
    enviarDatoPUT("/dispositivo/tolva_baja.json", "false");
    String fecha = obtenerFechaCompleta();
    String detalle = String((int)round(pesoAgregado)) + "g servidos (" + origenDispensa + ")";
    String logJson = "{\"tipo\":\"dispensacion\",\"detalle\":\"" + detalle + "\",\"timestamp\":\"" + fecha + "\"}";
    enviarDatoPOST("/logs.json", logJson);

    // Crea el nodo de seguimiento para cruzar lo servido contra lo que el gato coma en sus próximas visitas
    idSesionActual = obtenerIdSesion();
    gramosComidosSesion = 0.0f;
    String horaDisp = obtenerHoraMinuto();
    String sesionJson = "{\"origen\":\"" + origenDispensa + "\","
                        "\"hora_dispensado\":\"" + horaDisp + "\","
                        "\"gramos_servidos\":" + String((int)round(pesoAgregado)) + ","
                        "\"hora_fue_a_comer\":\"Pendiente\","
                        "\"gramos_comidos\":0}";
    enviarDatoPUT("/historial_rutinas/" + idSesionActual + ".json", sesionJson);
  }
}

// Cancela cualquier dispensa activa o pausada (usado por parada manual 's', tara 't' y calibración 'c')
void interrumpirSiActivo(const char* motivo) {
  dispensaPausadaPorIntruso = false;
  pesoMetaTotalPendiente = 0.0f;
  if (estadoDispensa != ESTADO_INACTIVO) {
    detenerServo(motivo, false, false, false, false);
  } else {
    pesoBaseRegistrado = false;
  }
}

// Inicia una orden de dispensación hacia 'metaTotalObjetivo', abriendo compuertas primero si estaban cerradas
void iniciarDispensa(float metaTotalObjetivo, String origen, bool esReanudacion) {
  if (metaTotalObjetivo <= 0.0f || estadoDispensa != ESTADO_INACTIVO) return;

  // Solo toma el peso base de referencia al principio de la orden (no al reanudar tras pausa)
  if (!esReanudacion) {
    pesoBaseSesion = balanza.wait_ready_timeout(200) ? leerPesoPlato() : 0.0f;
    pesoBaseRegistrado = true;
  }

  // Si hay un tag no autorizado frente al lector, deja la orden en cola y mantiene compuertas cerradas
  if (tagNoAutorizadoPresente) {
    Serial.println("!! DISPENSA EN ESPERA: Tag NFC no autorizado presente. Se servira al alejarse.\n");
    pesoMetaTotalPendiente = metaTotalObjetivo;
    origenPendiente = origen;
    dispensaPausadaPorIntruso = true;
    cerrarCompuertas();
    return;
  }

  pesoMetaTotal = metaTotalObjetivo;
  origenDispensa = origen;
  esReanudacionActual = esReanudacion;

  unsigned long ahora = millis();
  inicioDispensa = ahora;
  tiempoUltimoAvance = ahora;
  marcaTiempoFase = ahora;

  Serial.printf(">> %s hasta %.1f g totales [%s]...\n",
                esReanudacion ? "REANUDANDO" : "DISPENSANDO",
                pesoMetaTotal, origen.c_str());

  // Si las compuertas estaban cerradas, espera el margen de apertura; si ya estaban abiertas, gira directo
  if (!tapaAbierta) {
    abrirCompuertas();
    estadoDispensa = ESTADO_ABRIENDO_COMPUERTA;
  } else {
    iniciarGiroDispensador(ahora, esReanudacion);
  }
}

// Avanza la máquina de estados no bloqueante de dosificación en cada iteración del loop()
void actualizarDispensa() {
  if (estadoDispensa == ESTADO_INACTIVO) return;

  unsigned long ahora = millis();

  // Protección global ante cualquier fallo prolongado
  if (ahora - inicioDispensa >= TIMEOUT_GLOBAL_MS) {
    detenerServo("SEGURIDAD: Timeout global alcanzado", false, true, false, true);
    return;
  }

  switch (estadoDispensa) {
    // Fase 1: Da tiempo a los servos SG92R para abrir por completo antes de empezar a soltar comida
    case ESTADO_ABRIENDO_COMPUERTA:
      if (ahora - marcaTiempoFase >= MARGEN_APERTURA_COMPUERTA) {
        if (!balanza.is_ready()) return;
        iniciarGiroDispensador(millis(), esReanudacionActual);
      }
      break;

    // Fase 2: Monitorea cada muestra del HX711, calcula flujo (g/s) y corta en 1 lectura al proyectar la meta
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

          // Corte directo si ya casi llega a la meta, o predictivo sumando la comida en vuelo
          bool corteDirecto = (pesoActual >= (pesoMetaTotal - CAIDA_MIN_G));
          bool cortePredictivo = (avanceTramo >= avanceMinCorte) &&
                                 (muestrasHistorial >= 2) &&
                                 (pesoProyectado >= pesoMetaTotal);

          if (corteDirecto || cortePredictivo) {
            servoDispensador.detach();
            estadoDispensa = ESTADO_ESPERA_CAIDA;
            marcaTiempoFase = ahora;
            Serial.printf("   -> Corte rapido (Plato %.1f g, Flujo %.1f g/s, vuelo +%.1f g), esperando caida (%lu ms)...\n",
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
        detenerServo("SEGURIDAD: Sin flujo detectado o tolva vacia", false, true, false, false);
      }
      break;

    // Fase 3: Espera a que caiga y se asiente toda la comida en vuelo para decidir si terminar o dar otro tramo
    case ESTADO_ESPERA_CAIDA:
      if (ahora - marcaTiempoFase >= TIEMPO_CAIDA_MS) {
        if (!balanza.is_ready()) {
          if (ahora - marcaTiempoFase >= TIEMPO_CAIDA_MS + TIMEOUT_SIN_FLUJO_MS) {
            detenerServo("SEGURIDAD: HX711 sin respuesta tras caida", false, false, false, false);
          }
          return;
        }

        float pesoActualPlato = leerPesoPlato();
        float faltante = pesoMetaTotal - pesoActualPlato;
        Serial.printf("[Estabilizado] Plato: %.1f / %.1f g (faltan %.1f g)\n",
                      pesoActualPlato, pesoMetaTotal,
                      faltante > 0.0f ? faltante : 0.0f);

        // Meta alcanzada dentro de la tolerancia normal
        if (faltante <= TOLERANCIA_FINAL_G) {
          detenerServo("Peso objetivo alcanzado", false, false, true, false);
          return;
        }

        // Protección anti-sobrepaso: no vuelve a arrancar si falta menos de medio bache físico
        if (faltante <= UMBRAL_MIN_REARRANQUE_G) {
          detenerServo("Racion completada (evitado sobrepaso por bache minimo)", false, false, true, false);
          return;
        }

        // Si aún falta bastante comida (> UMBRAL_MIN_REARRANQUE_G), inicia un nuevo tramo continuo
        iniciarGiroDispensador(millis(), false);
      }
      break;

    default:
      break;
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
    iniciarDispensa(gramosMeta, origen, false);
  }
}

// Consulta en Firebase si el usuario presionó "Dispensar ahora" desde la app móvil
void revisarOrdenDispensar() {
  String estado = leerDatoGET("/dispositivo/dispensar_ahora.json");
  if (estado == "true") {
    // Apaga la bandera primero para evitar ejecuciones duplicadas
    enviarDatoPUT("/dispositivo/dispensar_ahora.json", "false");

    String gramosStr = leerDatoGET("/dispositivo/gramos_manual.json");
    float gramosMeta = gramosStr.toFloat();

    if (gramosMeta <= 0.0f) {
      Serial.println(">> [App Manual] Cantidad invalida o en 0. No se dispensa.");
      return;
    }

    solicitarDispensaConCompensacion(gramosMeta, "App Manual");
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

// Muestra en el Monitor Serie un resumen de hora NTP, Wi-Fi, balanza, compuertas y estado del dispensador
void mostrarEstadoSistema() {
  float pesoPlato = balanza.wait_ready_timeout(200) ? leerPesoPlato() : 0.0f;
  Serial.println("\n--- ESTADO DEL COMEDERO ---");
  Serial.printf("  Hora NTP ESP32: %s\n", obtenerFechaCompleta().c_str());
  Serial.printf("  Wi-Fi:          %s\n", (WiFi.status() == WL_CONNECTED) ? "CONECTADO" : "DESCONECTADO");
  Serial.printf("  Plato:          %.1f g (factorCalibracion = %.3f)\n", pesoPlato, factorCalibracion);
  Serial.printf("  Ultimo horario: '%s'\n", ultimoMinutoDispensado.c_str());
  Serial.printf("  Compuertas:     %s\n", tapaAbierta ? "ABIERTAS" : "CERRADAS");
  Serial.printf("  Dispensador:    %s%s\n\n",
                (estadoDispensa == ESTADO_INACTIVO) ? "INACTIVO" : "ACTIVO",
                dispensaPausadaPorIntruso ? " (PAUSADO POR INTRUSO)" : "");
}

// Interpreta comandos de prueba, calibración y emergencia enviados desde el Monitor Serie
void leerComandosSerie() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

  // 's' -> Parada manual de emergencia (detiene motor o cancela pausa pendiente)
  if (cmd.equalsIgnoreCase("s")) {
    if (estadoDispensa != ESTADO_INACTIVO) {
      interrumpirSiActivo("Parada manual por usuario (Serial)");
    } else if (dispensaPausadaPorIntruso) {
      dispensaPausadaPorIntruso = false;
      pesoMetaTotalPendiente = 0.0f;
      pesoBaseRegistrado = false;
      Serial.println(">> Dispensa pausada cancelada manualmente.\n");
    } else {
      Serial.println(">> El dispensador ya esta detenido.");
    }
    return;
  }

  // 'i' -> Imprime información de estado del sistema
  if (cmd.equalsIgnoreCase("i")) {
    mostrarEstadoSistema();
    return;
  }

  // 'r' -> Descarga y muestra el diagnóstico de /rutinas.json junto a la hora NTP actual
  if (cmd.equalsIgnoreCase("r")) {
    comprobarHorariosFirebase("", true);
    return;
  }

  // 't' -> Pone a cero (tara) la balanza y sincroniza 0 g en Firebase
  if (cmd.equalsIgnoreCase("t")) {
    interrumpirSiActivo("Interrumpido para tara");
    Serial.println(">> Haciendo tara (sin peso en el plato)...");
    balanza.tare(20);
    enviarDatoPUT("/dispositivo/peso_actual_plato.json", "0");
    Serial.println(">> Cero listo.\n");
    return;
  }

  // 'c <g>' -> Recalibra factorCalibracion usando una masa conocida colocada en el plato
  if (cmd.startsWith("c") || cmd.startsWith("C")) {
    interrumpirSiActivo("Interrumpido para calibracion");
    float pesoConocido = cmd.substring(1).toFloat();
    if (pesoConocido <= 0.0f) {
      Serial.println("Formato invalido. Ejemplo: c 100");
      return;
    }
    double lecturaNeta = balanza.get_value(15);
    factorCalibracion = lecturaNeta / pesoConocido;
    balanza.set_scale(factorCalibracion);
    Serial.printf(">> Calibrado! Tu factorCalibracion = %.3f\n", factorCalibracion);
    Serial.printf("   Comprobacion -> Peso actual: %.1f g\n\n", leerPeso(10));
    return;
  }

  // 'h HH:MM' -> Simula una hora específica para probar las rutinas almacenadas en Firebase
  if (cmd.startsWith("h") || cmd.startsWith("H")) {
    if (estadoDispensa != ESTADO_INACTIVO) {
      Serial.println("Deten la dispensa primero con 's' antes de simular una rutina.");
      return;
    }
    int hh = -1, mm = -1;
    const char* args = cmd.c_str() + 1;
    if (sscanf(args, "%d:%d", &hh, &mm) != 2) {
      sscanf(args, "%d %d", &hh, &mm);
    }
    if (hh >= 0 && hh <= 23 && mm >= 0 && mm <= 59) {
      char horaBuf[6];
      snprintf(horaBuf, sizeof(horaBuf), "%02d:%02d", hh, mm);
      Serial.printf(">> Simulando horario %s contra Firebase...\n", horaBuf);
      comprobarHorariosFirebase(String(horaBuf), false);
    } else {
      Serial.println("Formato invalido. Ejemplo: h 07:00");
    }
    return;
  }

  // 'm <g>' -> Dispensa hasta una meta total en el plato compensando lo que ya había
  if (cmd.startsWith("m") || cmd.startsWith("M")) {
    if (estadoDispensa != ESTADO_INACTIVO) {
      Serial.println("Ya hay una dispensa en curso. Envia 's' para detenerla.");
      return;
    }
    float gramosMeta = cmd.substring(1).toFloat();
    if (gramosMeta > 0.0f) {
      solicitarDispensaConCompensacion(gramosMeta, "Serial Meta");
    } else {
      Serial.println("Formato invalido. Ejemplo: m 30");
    }
    return;
  }

  // '<g>' -> Número suelto: dispensa esa cantidad adicional sumándola al peso actual del plato
  float gramos = cmd.toFloat();
  if (gramos > 0.0f) {
    if (estadoDispensa != ESTADO_INACTIVO) {
      Serial.println("Ya hay una dispensa en curso. Envia 's' para detenerla.");
      return;
    }
    float pesoActual = balanza.wait_ready_timeout(200) ? leerPesoPlato() : 0.0f;
    iniciarDispensa(pesoActual + gramos, "Serial Directo", false);
  } else {
    Serial.println("Comando no reconocido. Usa: [<g>] | [m <g>] | [h HH:MM] | [r] | [t] | [c <g>] | [i] | [s]");
  }
}

// ==========================================
// 9. SETUP Y LOOP PRINCIPAL
// ==========================================

// Inicializa periféricos (Serial, SPI/RFID, 3 servos, HX711), conecta Wi-Fi/NTP y verifica Firebase
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(30); // Timeout corto para evitar bloqueos al leer comandos sin salto de línea
  delay(300);

  // 1. Inicializar bus SPI y módulo RFID MFRC522
  SPI.begin();
  rfid.PCD_Init();

  // 2. Reservar 3 timers PWM independientes en la ESP32 para los 3 servomotores
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);

  // 3. Configurar servo dispensador (se deja en detach para que no vibre ni consuma en reposo)
  servoDispensador.setPeriodHertz(50);
  servoDispensador.attach(SERVO_DISPENSADOR_PIN, 300, 2500);
  servoDispensador.detach();

  // 4. Configurar servos de compuertas (50 Hz, 500–2400 us) y llevarlos a posición cerrada
  servoTapaR.setPeriodHertz(50);
  servoTapaL.setPeriodHertz(50);
  servoTapaR.attach(SERVO_TAPA_R_PIN, 500, 2400);
  servoTapaL.attach(SERVO_TAPA_L_PIN, 500, 2400);
  inicializarCompuertasCerradas();

  // 5. Inicializar celda de carga HX711 y hacer tara con el plato vacío
  balanza.begin(DT_PIN, SCK_PIN);
  Serial.println("No pongas peso en la balanza (solo el plato vacio)...");
  delay(2000);
  balanza.set_scale(factorCalibracion);
  balanza.tare(20);

  // 6. Conectar a la red Wi-Fi con reconexión automática habilitada
  Serial.print("Conectando a Wi-Fi");
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\n¡Wi-Fi conectado!");

  // 7. Sincronizar reloj interno vía NTP con 3 servidores de respaldo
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

  // 8. Publicar estado inicial del comedero en Firebase RTDB
  enviarDatoPUT("/dispositivo/estado_wifi.json", "true");
  enviarDatoPUT("/dispositivo/peso_actual_plato.json", "0");
  enviarDatoPUT("/dispositivo/tolva_baja.json", "false");

  Serial.println("\n=== COMEDERO LISTO (CORTE RAPIDO + RUTINAS ROBUSTAS + FIREBASE) ===");
  Serial.println("Comandos: [<g>] directo | [m <g>] meta | [h HH:MM] probar rutina | [r] ver rutinas | [t] tara | [c <g>] cal | [i] info | [s] parar\n");

  // 9. Imprimir en arranque las rutinas vigentes en Firebase para verificación inmediata
  comprobarHorariosFirebase("", true);
}

// Bucle principal no bloqueante: prioriza control local (Serial, RFID, dispensa) y consulta Firebase solo en reposo
void loop() {
  // Tareas críticas en tiempo real (se ejecutan siempre en cada vuelta del loop)
  leerComandosSerie();
  actualizarRFID();
  actualizarDispensa();

  // Tareas de red con Firebase (solo corren cuando no hay dispensa activa ni pausada por intruso)
  if (estadoDispensa == ESTADO_INACTIVO && !dispensaPausadaPorIntruso) {
    unsigned long ahora = millis();

    // Cada 3 s: revisa si la app móvil solicitó una dispensación manual
    if (ahora - ultimoChequeoManual >= 3000) {
      ultimoChequeoManual = ahora;
      revisarOrdenDispensar();
      if (estadoDispensa != ESTADO_INACTIVO) return; // Sale al instante si se disparó una dispensa
    }

    // Cada 5 s: revisa si alguna rutina activa en Firebase coincide con la hora actual
    if (ahora - ultimoChequeoHorarios >= 5000) {
      ultimoChequeoHorarios = ahora;
      comprobarHorariosFirebase("", false);
      if (estadoDispensa != ESTADO_INACTIVO) return;
    }

    // Cada 5 s: reporta peso en reposo y estado de compuertas por Serial y hacia Firebase
    if (ahora - ultimoEnvioPeso >= 5000) {
      ultimoEnvioPeso = ahora;
      if (balanza.is_ready()) {
        float peso = leerPeso(5);
        Serial.printf("[%s] Peso: %.1f g | Compuertas: %s\n",
                      obtenerHoraSegundos().c_str(), peso, tapaAbierta ? "ABIERTAS" : "CERRADAS");
        enviarDatoPUT("/dispositivo/peso_actual_plato.json", String((int)round(peso)));
      }
    }
  }
}
