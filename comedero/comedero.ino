#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <SPI.h>
#include <MFRC522.h>
#include <ESP32Servo.h>
#include "HX711.h"
#include "time.h"

// ==========================================
// 1. CONFIGURACIÓN WI-FI, FIREBASE Y RELOJ
// ==========================================
const char* ssid = "Tallertest";
const char* password = "12345678";
const String firebaseUrl = "https://test-9d590-default-rtdb.firebaseio.com"; // SIN / al final

const char* ntpServer1 = "pool.ntp.org";
const char* ntpServer2 = "time.nist.gov";
const char* ntpServer3 = "time.google.com";
const long gmtOffset_sec = -6 * 3600; // GMT-6 El Salvador
const int daylightOffset_sec = 0;

// ==========================================
// 2. DEFINICIÓN DE PINES Y PARÁMETROS HARDWARE
// ==========================================
// --- Balanza HX711 ---
#define DT_PIN                16
#define SCK_PIN               17

// --- Servo Dispensador (360° rotación continua, solo giro de dispensado) ---
#define SERVO_DISPENSADOR_PIN 25
#define SERVO_FEED_US         400

// --- Lector RFID / NFC (SPI: SCK=18, MISO=19, MOSI=23) ---
#define RFID_SS_PIN           5
#define RFID_RST_PIN          22

// --- Servos de Compuertas (SG92R derecha e izquierda) ---
#define SERVO_TAPA_R_PIN      13
#define SERVO_TAPA_L_PIN      14

// --- Ángulos y temporización de compuertas ---
const int ANGULO_CERRADO_R                     = 10;
const int ANGULO_ABIERTO_R                     = 170;
const int ANGULO_CERRADO_L                     = 180;
const int ANGULO_ABIERTO_L                     = 10;
const unsigned long MARGEN_APERTURA_COMPUERTA  = 1000;
const unsigned long TIEMPO_CIERRE_MS           = 1500;
const unsigned long INTERVALO_LECTURA_RFID_MS  = 80;

// --- UID del tag autorizado ---
const byte UID_AUTORIZADO_LEN                  = 4;
const byte UID_AUTORIZADO[UID_AUTORIZADO_LEN]  = { 0x21, 0x12, 0xD5, 0x1D };

// --- Seguridad por tiempo sin flujo / tolva vacía ---
const unsigned long TIMEOUT_GLOBAL_MS          = 30000; // Límite máximo total de una dispensa (30 s)
const unsigned long TIMEOUT_SIN_FLUJO_MS       = 6000;  // 6 s sin subir peso -> detiene y marca tolva baja
const float MIN_AVANCE_G                       = 1.0;   // Incremento mínimo (g) para confirmar flujo real

// --- Balanza, corte dinámico rápido y márgenes de error ---
float factorCalibracion                        = 467.1;
const float ZONA_MUERTA_PLATO                  = 1.5;   // Filtra deriva/ruido del plato en reposo
const float ZONA_MUERTA_AVANCE                 = 0.4;   // Filtra ruido pequeño durante la dispensa
const float TOLERANCIA_FINAL_G                 = 2.0;   // Margen de error directo respecto a la meta
const float UMBRAL_MIN_REARRANQUE_G            = 8.5;   // Mitad de un bache (~17 g): no rearranca si falta <= 8.5 g
const unsigned long TIEMPO_CAIDA_MS            = 2000;  // Tiempo (ms) para que caiga toda la comida antes de cerrar

// Parámetros del corte dinámico rápido (caída en vuelo ≈ flujo_g_s * FACTOR_VUELO_S)
const int   VENTANA_FLUJO                      = 3;
const float FACTOR_VUELO_S                     = 0.65;
const float CAIDA_MIN_G                        = 2.5;
const float CAIDA_MAX_G                        = 12.0;
const float MIN_PESO_CORTE_G                   = 2.0;

// Seguimiento de la sesión de comida actual para el Dashboard
String idSesionActual     = "";
float gramosComidosSesion = 0.0f;
float pesoAntesDeComer    = 0.0f;
String horaInicioVisita   = "";

// ==========================================
// 3. OBJETOS Y VARIABLES DE ESTADO
// ==========================================
HX711 balanza;
MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);
Servo servoDispensador;
Servo servoTapaR;
Servo servoTapaL;

enum EstadoDispensa {
  ESTADO_INACTIVO,
  ESTADO_ABRIENDO_COMPUERTA,
  ESTADO_DISPENSANDO,
  ESTADO_ESPERA_CAIDA
};

EstadoDispensa estadoDispensa = ESTADO_INACTIVO;

// Control de peso basado en meta total del plato
float pesoBaseSesion      = 0.0f;
float pesoMetaTotal       = 0.0f;
float pesoInicialTramo    = 0.0f;
float ultimoPesoAvance    = 0.0f;
float pesoAnterior        = 0.0f;
String origenDispensa     = "Manual";
bool pesoBaseRegistrado   = false;
bool esReanudacionActual  = false;

// Buffer circular para cálculo dinámico rápido de flujo (g/s)
float historialPeso[VENTANA_FLUJO];
unsigned long historialTiempo[VENTANA_FLUJO];
int indiceHistorial       = 0;
int muestrasHistorial     = 0;

// Variables para pausar y reanudar ante tag no autorizado
bool dispensaPausadaPorIntruso = false;
float pesoMetaTotalPendiente   = 0.0f;
String origenPendiente         = "";

// Temporizadores de dispensa
unsigned long inicioDispensa     = 0;
unsigned long tiempoUltimoAvance = 0;
unsigned long marcaTiempoFase    = 0;

// Control de compuertas y RFID
bool tapaAbierta                          = false;
bool tagAutorizadoPresente                = false;
bool tagNoAutorizadoPresente              = false;
unsigned long ultimaLecturaRFID           = 0;
unsigned long ultimaDeteccionAutorizada   = 0;
unsigned long ultimaDeteccionNoAutorizada = 0;

// Temporizadores de Firebase
unsigned long ultimoChequeoManual   = 0;
unsigned long ultimoChequeoHorarios = 0;
unsigned long ultimoEnvioPeso       = 0;
String ultimoMinutoDispensado       = "";

// Prototipos adelantados
float leerPesoPlato();
float leerCrudoMediana3();
void iniciarDispensa(float metaTotalObjetivo, String origen, bool esReanudacion = false);
void pausarDispensaPorIntruso();
void detenerServo(const char* motivo, bool cerrarInmediato = false, bool esAlertaTolva = false, bool registrarLog = true, bool esperarCaida = false);
void comprobarHorariosFirebase(String horaSimulada = "", bool soloListar = false);

// ==========================================
// 4. FUNCIONES DE FIREBASE Y RELOJ NTP
// ==========================================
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

void enviarDatoPUT(String ruta, String valorJson) {
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  http.setTimeout(4000);
  http.begin(firebaseUrl + ruta);
  http.addHeader("Content-Type", "application/json");
  http.PUT(valorJson);
  http.end();
}

void enviarDatoPOST(String ruta, String valorJson) {
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  http.setTimeout(4000);
  http.begin(firebaseUrl + ruta);
  http.addHeader("Content-Type", "application/json");
  http.POST(valorJson);
  http.end();
}

String obtenerHoraMinuto() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return "";
  char buffer[6];
  strftime(buffer, sizeof(buffer), "%H:%M", &timeinfo);
  return String(buffer);
}

String obtenerHoraSegundos() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return "--:--:--";
  char buffer[9];
  strftime(buffer, sizeof(buffer), "%H:%M:%S", &timeinfo);
  return String(buffer);
}

String obtenerFechaCompleta() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return "2026-11-28 00:00:00";
  char buffer[25];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &timeinfo);
  return String(buffer);
}

String obtenerIdSesion() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return String(millis());
  char buffer[25];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d_%H-%M-%S", &timeinfo);
  return String(buffer);
}

// Normaliza "7:5", "07:05" o "07:05:00" a formato estandar "07:05"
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

float parsearFloat(JsonVariant v) {
  if (v.is<float>() || v.is<double>() || v.is<int>() || v.is<long>()) return v.as<float>();
  if (v.is<const char*>()) return String(v.as<const char*>()).toFloat();
  return 0.0f;
}

// ==========================================
// 5. FUNCIONES DE COMPUERTAS Y RFID / NFC
// ==========================================
void abrirCompuertas() {
  if (tapaAbierta) return;
  servoTapaR.write(ANGULO_ABIERTO_R);
  servoTapaL.write(ANGULO_ABIERTO_L);
  tapaAbierta = true;
  Serial.println(">> Compuertas ABIERTAS (R y L).");
}

void cerrarCompuertas() {
  if (!tapaAbierta) return;
  servoTapaR.write(ANGULO_CERRADO_R);
  servoTapaL.write(ANGULO_CERRADO_L);
  tapaAbierta = false;
  Serial.println(">> Compuertas CERRADAS (R y L).");
}

void inicializarCompuertasCerradas() {
  servoTapaR.write(ANGULO_CERRADO_R);
  servoTapaL.write(ANGULO_CERRADO_L);
  tapaAbierta = false;
}

bool detectarTarjeta() {
  byte bufferATQA[2];
  byte bufferSize = sizeof(bufferATQA);

  rfid.PCD_WriteRegister(MFRC522::TxModeReg, 0x00);
  rfid.PCD_WriteRegister(MFRC522::RxModeReg, 0x00);
  rfid.PCD_WriteRegister(MFRC522::ModWidthReg, 0x26);

  MFRC522::StatusCode status = rfid.PICC_WakeupA(bufferATQA, &bufferSize);
  if (status != MFRC522::STATUS_OK && status != MFRC522::STATUS_COLLISION) {
    return false;
  }
  return rfid.PICC_ReadCardSerial();
}

bool esTagAutorizado() {
  if (rfid.uid.size != UID_AUTORIZADO_LEN) return false;
  for (byte i = 0; i < UID_AUTORIZADO_LEN; i++) {
    if (rfid.uid.uidByte[i] != UID_AUTORIZADO[i]) return false;
  }
  return true;
}

void imprimirUID() {
  Serial.print("UID:");
  for (byte i = 0; i < rfid.uid.size; i++) {
    Serial.print(rfid.uid.uidByte[i] < 0x10 ? " 0" : " ");
    Serial.print(rfid.uid.uidByte[i], HEX);
  }
  Serial.println();
}

void actualizarCompuertas(unsigned long ahora) {
  if (tagAutorizadoPresente && (ahora - ultimaDeteccionAutorizada >= TIEMPO_CIERRE_MS)) {
    tagAutorizadoPresente = false;
    Serial.println(">> Tag autorizado alejado.");

    if (idSesionActual != "" && balanza.wait_ready_timeout(200)) {
      float pesoDespues = leerPesoPlato();
      float comido = pesoAntesDeComer - pesoDespues;

      if (comido >= 1.0f) {
        gramosComidosSesion += comido;
        Serial.printf(">> El gato comio %.1f g (Total en rutina: %.1f g)\n", comido, gramosComidosSesion);
        enviarDatoPUT("/historial_rutinas/" + idSesionActual + "/gramos_comidos.json", String((int)round(gramosComidosSesion)));
        enviarDatoPUT("/historial_rutinas/" + idSesionActual + "/hora_fue_a_comer.json", "\"" + horaInicioVisita + "\"");
      }
    }
  }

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

  bool debeEstarAbierta = !tagNoAutorizadoPresente &&
                          (tagAutorizadoPresente || estadoDispensa != ESTADO_INACTIVO);

  if (debeEstarAbierta && !tapaAbierta) {
    abrirCompuertas();
  } else if (!debeEstarAbierta && tapaAbierta) {
    cerrarCompuertas();
  }
}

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

        if (esNuevaVisita) {
          imprimirUID();
          Serial.println(">> NFC AUTORIZADO -> Acceso permitido.");
          abrirCompuertas();

          pesoAntesDeComer = balanza.wait_ready_timeout(200) ? leerPesoPlato() : 0.0f;
          horaInicioVisita = obtenerHoraMinuto();

          String fecha = obtenerFechaCompleta();
          String logJson = "{\"tipo\":\"acceso_nfc\",\"detalle\":\"Tapa abierta - Gato detectado\",\"timestamp\":\"" + fecha + "\"}";
          enviarDatoPOST("/logs.json", logJson);
          ultimaDeteccionAutorizada = millis();
        }
      } else {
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

      rfid.PICC_HaltA();
      rfid.PCD_StopCrypto1();
    }
  }

  actualizarCompuertas(millis());
}

// ==========================================
// 6. FUNCIONES DE BALANZA, FLUJO DINÁMICO Y MOTOR
// ==========================================
float aplicarZonaMuerta(float valor, float umbral = ZONA_MUERTA_PLATO) {
  return (fabs(valor) < umbral) ? 0.0f : valor;
}

float leerPeso(int muestras) {
  return aplicarZonaMuerta(balanza.get_units(muestras), ZONA_MUERTA_PLATO);
}

float leerCrudoMediana3() {
  float a = balanza.get_units(1);
  float b = balanza.get_units(1);
  float c = balanza.get_units(1);

  if (a > b) { float tmp = a; a = b; b = tmp; }
  if (b > c) { float tmp = b; b = c; c = tmp; }
  if (a > b) { float tmp = a; a = b; b = tmp; }
  return b;
}

float leerPesoPlato() {
  float peso = aplicarZonaMuerta(leerCrudoMediana3(), ZONA_MUERTA_PLATO);
  return (peso > 0.0f) ? peso : 0.0f;
}

void arrancarMotorDispensador() {
  servoDispensador.attach(SERVO_DISPENSADOR_PIN, 300, 2500);
  servoDispensador.writeMicroseconds(SERVO_FEED_US);
}

void reiniciarVentanaFlujo() {
  indiceHistorial = 0;
  muestrasHistorial = 0;
}

void registrarMuestraFlujo(float pesoActual, unsigned long ahora) {
  historialPeso[indiceHistorial] = pesoActual;
  historialTiempo[indiceHistorial] = ahora;
  indiceHistorial = (indiceHistorial + 1) % VENTANA_FLUJO;
  if (muestrasHistorial < VENTANA_FLUJO) {
    muestrasHistorial++;
  }
}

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

float estimarCaidaEnVuelo(float flujoGs) {
  float estimada = flujoGs * FACTOR_VUELO_S;
  return constrain(estimada, CAIDA_MIN_G, CAIDA_MAX_G);
}

void iniciarGiroDispensador(unsigned long ahora, bool evaluarAntiSobrepaso) {
  float pesoActualCrudo = leerCrudoMediana3();
  float pesoActualLimpio = aplicarZonaMuerta(pesoActualCrudo, ZONA_MUERTA_PLATO);
  if (pesoActualLimpio < 0.0f) pesoActualLimpio = 0.0f;

  float faltanteReal = pesoMetaTotal - pesoActualLimpio;

  if (faltanteReal <= TOLERANCIA_FINAL_G) {
    detenerServo("Meta ya alcanzada en el plato (sin nuevo giro)", false, false, true, false);
    return;
  }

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

  if (!tagAutorizadoPresente) {
    cerrarCompuertas();
  }

  if (esAlertaTolva) {
    enviarDatoPUT("/dispositivo/tolva_baja.json", "true");
  } else if (registrarLog) {
    enviarDatoPUT("/dispositivo/tolva_baja.json", "false");
    String fecha = obtenerFechaCompleta();
    String detalle = String((int)round(pesoAgregado)) + "g servidos (" + origenDispensa + ")";
    String logJson = "{\"tipo\":\"dispensacion\",\"detalle\":\"" + detalle + "\",\"timestamp\":\"" + fecha + "\"}";
    enviarDatoPOST("/logs.json", logJson);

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

void interrumpirSiActivo(const char* motivo) {
  dispensaPausadaPorIntruso = false;
  pesoMetaTotalPendiente = 0.0f;
  if (estadoDispensa != ESTADO_INACTIVO) {
    detenerServo(motivo, false, false, false, false);
  } else {
    pesoBaseRegistrado = false;
  }
}

void iniciarDispensa(float metaTotalObjetivo, String origen, bool esReanudacion) {
  if (metaTotalObjetivo <= 0.0f || estadoDispensa != ESTADO_INACTIVO) return;

  if (!esReanudacion) {
    pesoBaseSesion = balanza.wait_ready_timeout(200) ? leerPesoPlato() : 0.0f;
    pesoBaseRegistrado = true;
  }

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

  if (!tapaAbierta) {
    abrirCompuertas();
    estadoDispensa = ESTADO_ABRIENDO_COMPUERTA;
  } else {
    iniciarGiroDispensador(ahora, esReanudacion);
  }
}

void actualizarDispensa() {
  if (estadoDispensa == ESTADO_INACTIVO) return;

  unsigned long ahora = millis();

  if (ahora - inicioDispensa >= TIMEOUT_GLOBAL_MS) {
    detenerServo("SEGURIDAD: Timeout global alcanzado", false, true, false, true);
    return;
  }

  switch (estadoDispensa) {
    case ESTADO_ABRIENDO_COMPUERTA:
      if (ahora - marcaTiempoFase >= MARGEN_APERTURA_COMPUERTA) {
        if (!balanza.is_ready()) return;
        iniciarGiroDispensador(millis(), esReanudacionActual);
      }
      break;

    case ESTADO_DISPENSANDO:
      if (balanza.is_ready()) {
        float pesoActual = balanza.get_units(1);
        float delta = pesoActual - pesoAnterior;
        bool esPicoAislado = (delta > 12.0f);
        pesoAnterior = pesoActual;

        if (!esPicoAislado) {
          float avanceTramo = pesoActual - pesoInicialTramo;
          registrarMuestraFlujo(pesoActual, ahora);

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

      if (ahora - tiempoUltimoAvance >= TIMEOUT_SIN_FLUJO_MS) {
        detenerServo("SEGURIDAD: Sin flujo detectado o tolva vacia", false, true, false, false);
      }
      break;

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

        if (faltante <= TOLERANCIA_FINAL_G) {
          detenerServo("Peso objetivo alcanzado", false, false, true, false);
          return;
        }

        if (faltante <= UMBRAL_MIN_REARRANQUE_G) {
          detenerServo("Racion completada (evitado sobrepaso por bache minimo)", false, false, true, false);
          return;
        }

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

void revisarOrdenDispensar() {
  String estado = leerDatoGET("/dispositivo/dispensar_ahora.json");
  if (estado == "true") {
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

void leerComandosSerie() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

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

  if (cmd.equalsIgnoreCase("i")) {
    mostrarEstadoSistema();
    return;
  }

  // 'r' -> Listar las rutinas que actualmente lee la ESP32 desde Firebase y su reloj NTP
  if (cmd.equalsIgnoreCase("r")) {
    comprobarHorariosFirebase("", true);
    return;
  }

  if (cmd.equalsIgnoreCase("t")) {
    interrumpirSiActivo("Interrumpido para tara");
    Serial.println(">> Haciendo tara (sin peso en el plato)...");
    balanza.tare(20);
    enviarDatoPUT("/dispositivo/peso_actual_plato.json", "0");
    Serial.println(">> Cero listo.\n");
    return;
  }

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
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(30);
  delay(300);

  SPI.begin();
  rfid.PCD_Init();

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);

  servoDispensador.setPeriodHertz(50);
  servoDispensador.attach(SERVO_DISPENSADOR_PIN, 300, 2500);
  servoDispensador.detach();

  servoTapaR.setPeriodHertz(50);
  servoTapaL.setPeriodHertz(50);
  servoTapaR.attach(SERVO_TAPA_R_PIN, 500, 2400);
  servoTapaL.attach(SERVO_TAPA_L_PIN, 500, 2400);
  inicializarCompuertasCerradas();

  balanza.begin(DT_PIN, SCK_PIN);
  Serial.println("No pongas peso en la balanza (solo el plato vacio)...");
  delay(2000);
  balanza.set_scale(factorCalibracion);
  balanza.tare(20);

  Serial.print("Conectando a Wi-Fi");
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\n¡Wi-Fi conectado!");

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

  enviarDatoPUT("/dispositivo/estado_wifi.json", "true");
  enviarDatoPUT("/dispositivo/peso_actual_plato.json", "0");
  enviarDatoPUT("/dispositivo/tolva_baja.json", "false");

  Serial.println("\n=== COMEDERO LISTO (CORTE RAPIDO + RUTINAS ROBUSTAS + FIREBASE) ===");
  Serial.println("Comandos: [<g>] directo | [m <g>] meta | [h HH:MM] probar rutina | [r] ver rutinas | [t] tara | [c <g>] cal | [i] info | [s] parar\n");

  // Muestra en arranque las rutinas actuales cargadas desde Firebase
  comprobarHorariosFirebase("", true);
}

void loop() {
  leerComandosSerie();
  actualizarRFID();
  actualizarDispensa();

  if (estadoDispensa == ESTADO_INACTIVO && !dispensaPausadaPorIntruso) {
    unsigned long ahora = millis();

    if (ahora - ultimoChequeoManual >= 3000) {
      ultimoChequeoManual = ahora;
      revisarOrdenDispensar();
      if (estadoDispensa != ESTADO_INACTIVO) return;
    }

    if (ahora - ultimoChequeoHorarios >= 5000) {
      ultimoChequeoHorarios = ahora;
      comprobarHorariosFirebase("", false);
      if (estadoDispensa != ESTADO_INACTIVO) return;
    }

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