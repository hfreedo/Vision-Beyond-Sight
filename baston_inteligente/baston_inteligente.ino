#include <Wire.h>
#include <Servo.h>
#include <SoftwareSerial.h>

// Baston inteligente experimental. No sustituye un baston blanco ni una ayuda certificada.
const byte PIN_BT_RX = 2;       // Nano RX <- HC-06 TX
const byte PIN_BT_TX = 3;       // Nano TX -> divisor resistivo -> HC-06 RX
const byte PIN_BUZZER = 6;
const byte PIN_TRIG = 7;
const byte PIN_ECHO = 8;
const byte PIN_SERVO = 9;

const byte MPU_ADDR = 0x68;
const int ANGULO_FRENTE = 72;   // Ajustar a la geometria real
const int ANGULO_SUELO = 132;   // Ajustar a la geometria real
const unsigned long PAUSA_SERVO_MS = 240;
const unsigned long PERIODO_POSICION_MS = 520;

const float AVISO_FRENTE_CM = 100.0;
const float PELIGRO_FRENTE_CM = 45.0;
const float MARGEN_DESNIVEL_CM = 14.0;
const float INCLINACION_CAIDA_GRADOS = 55.0;
const unsigned long CONFIRMAR_CAIDA_MS = 800;

SoftwareSerial bluetooth(PIN_BT_RX, PIN_BT_TX);
Servo soporteSensor;

enum PosicionSensor { FRENTE, SUELO };
PosicionSensor posicion = FRENTE;
unsigned long cambioPosicionMs = 0;
unsigned long inicioInclinacionMs = 0;
unsigned long ultimoBeepMs = 0;
unsigned long ultimoReporteMs = 0;

float distanciaFrente = -1;
float distanciaSuelo = -1;
float referenciaSuelo = 35.0;  // Se reemplaza durante la calibracion
float inclinacion = 0;
float baseAx = 0, baseAy = 0, baseAz = 1;
bool mpuDisponible = false;
bool alarmaCaida = false;
bool silenciado = false;
byte lecturasDesnivel = 0;

void escribirMPU(byte registro, byte valor) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(registro);
  Wire.write(valor);
  Wire.endTransmission();
}

bool leerMPU(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (byte)6) != 6) return false;
  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();
  ax = x / 16384.0;
  ay = y / 16384.0;
  az = z / 16384.0;
  return true;
}

float medirDistanciaCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(12);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long duracion = pulseIn(PIN_ECHO, HIGH, 24000UL);
  if (duracion == 0) return -1;
  float cm = duracion * 0.0343 / 2.0;
  return (cm >= 2.0 && cm <= 350.0) ? cm : -1;
}

float promedioDistancia(byte muestras) {
  float suma = 0;
  byte validas = 0;
  for (byte i = 0; i < muestras; i++) {
    float d = medirDistanciaCm();
    if (d > 0) { suma += d; validas++; }
    delay(65); // El HC-SR04 requiere separar los disparos.
  }
  return validas ? suma / validas : -1;
}

void calibrarSuelo() {
  noTone(PIN_BUZZER);
  soporteSensor.write(ANGULO_SUELO);
  delay(500);
  float medida = promedioDistancia(8);
  if (medida > 5 && medida < 120) {
    referenciaSuelo = medida;
    bluetooth.print(F("CAL_OK suelo_cm=")); bluetooth.println(referenciaSuelo, 1);
    Serial.print(F("CAL_OK suelo_cm=")); Serial.println(referenciaSuelo, 1);
    tone(PIN_BUZZER, 1600, 120);
  } else {
    bluetooth.println(F("CAL_ERROR revise sensor y postura"));
    Serial.println(F("CAL_ERROR revise sensor y postura"));
    tone(PIN_BUZZER, 250, 700);
  }

  if (mpuDisponible) {
    float sx = 0, sy = 0, sz = 0;
    byte validas = 0;
    for (byte i = 0; i < 40; i++) {
      float ax, ay, az;
      if (leerMPU(ax, ay, az)) { sx += ax; sy += ay; sz += az; validas++; }
      delay(10);
    }
    if (validas) {
      baseAx = sx / validas; baseAy = sy / validas; baseAz = sz / validas;
    }
  }
  posicion = FRENTE;
  soporteSensor.write(ANGULO_FRENTE);
  cambioPosicionMs = millis();
}

void actualizarInclinacion() {
  if (!mpuDisponible) return;
  float ax, ay, az;
  if (!leerMPU(ax, ay, az)) return;
  float normaActual = sqrt(ax * ax + ay * ay + az * az);
  float normaBase = sqrt(baseAx * baseAx + baseAy * baseAy + baseAz * baseAz);
  float coseno = (ax * baseAx + ay * baseAy + az * baseAz) / (normaActual * normaBase);
  inclinacion = acos(constrain(coseno, -1.0, 1.0)) * 180.0 / PI;
  bool fueraDePostura = inclinacion > INCLINACION_CAIDA_GRADOS;
  if (fueraDePostura) {
    if (inicioInclinacionMs == 0) inicioInclinacionMs = millis();
    if (millis() - inicioInclinacionMs >= CONFIRMAR_CAIDA_MS) alarmaCaida = true;
  } else {
    inicioInclinacionMs = 0;
    alarmaCaida = false;
  }
}

void actualizarSensor() {
  unsigned long ahora = millis();
  if (ahora - cambioPosicionMs < PAUSA_SERVO_MS) return;

  if (posicion == FRENTE) distanciaFrente = medirDistanciaCm();
  else {
    distanciaSuelo = medirDistanciaCm();
    bool sospechosa = distanciaSuelo < 0 || distanciaSuelo > referenciaSuelo + MARGEN_DESNIVEL_CM;
    if (sospechosa && lecturasDesnivel < 3) lecturasDesnivel++;
    else if (!sospechosa) lecturasDesnivel = 0;
  }

  if (ahora - cambioPosicionMs >= PERIODO_POSICION_MS) {
    posicion = (posicion == FRENTE) ? SUELO : FRENTE;
    soporteSensor.write(posicion == FRENTE ? ANGULO_FRENTE : ANGULO_SUELO);
    cambioPosicionMs = ahora;
  }
}

void actualizarAvisos() {
  bool desnivel = lecturasDesnivel >= 2;
  bool obstaculo = distanciaFrente > 0 && distanciaFrente < AVISO_FRENTE_CM;
  if (silenciado) { noTone(PIN_BUZZER); return; }

  unsigned long ahora = millis();
  if (alarmaCaida || desnivel) {
    if (ahora - ultimoBeepMs >= 180) {
      tone(PIN_BUZZER, alarmaCaida ? 420 : 2400, 130);
      ultimoBeepMs = ahora;
    }
  } else if (obstaculo) {
    unsigned long intervalo = map((long)constrain(distanciaFrente, PELIGRO_FRENTE_CM,
                                                   AVISO_FRENTE_CM),
                                  (long)PELIGRO_FRENTE_CM, (long)AVISO_FRENTE_CM, 120, 650);
    if (ahora - ultimoBeepMs >= intervalo) {
      tone(PIN_BUZZER, distanciaFrente < PELIGRO_FRENTE_CM ? 2100 : 1350, 85);
      ultimoBeepMs = ahora;
    }
  } else noTone(PIN_BUZZER);
}

void enviarEstadoA(Print &salida) {
  salida.print(F("EST frente=")); salida.print(distanciaFrente, 1);
  salida.print(F(" suelo=")); salida.print(distanciaSuelo, 1);
  salida.print(F(" ref=")); salida.print(referenciaSuelo, 1);
  salida.print(F(" incl=")); salida.print(inclinacion, 1);
  salida.print(F(" caida=")); salida.print(alarmaCaida ? 1 : 0);
  salida.print(F(" desnivel=")); salida.print(lecturasDesnivel >= 2 ? 1 : 0);
  salida.print(F(" mute=")); salida.println(silenciado ? 1 : 0);
}

void enviarEstado() {
  enviarEstadoA(bluetooth);
  enviarEstadoA(Serial);
}

void procesarComando(char c) {
  c = toupper(c);
  if (c == 'S') enviarEstado();
  else if (c == 'M') { silenciado = !silenciado; enviarEstado(); }
  else if (c == 'C') calibrarSuelo();
  else if (c == 'R') { alarmaCaida = false; inicioInclinacionMs = 0; }
}

void procesarComunicaciones() {
  if (bluetooth.available()) procesarComando(bluetooth.read());
  if (Serial.available()) procesarComando(Serial.read());
}

void setup() {
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  Serial.begin(115200);
  bluetooth.begin(9600);
  Wire.begin();

  Wire.beginTransmission(MPU_ADDR);
  mpuDisponible = (Wire.endTransmission() == 0);
  if (mpuDisponible) escribirMPU(0x6B, 0x00); // Despertar MPU-6050

  soporteSensor.attach(PIN_SERVO);
  soporteSensor.write(ANGULO_FRENTE);
  cambioPosicionMs = millis();
  bluetooth.println(F("BASTON_INICIADO: C=calibrar S=estado M=silencio R=reset"));
  Serial.println(F("BASTON_INICIADO: C=calibrar S=estado M=silencio R=reset"));
  delay(700);
  calibrarSuelo(); // Mantener el baston en postura normal y suelo plano al encender.
}

void loop() {
  procesarComunicaciones();
  actualizarInclinacion();
  actualizarSensor();
  actualizarAvisos();

  if (millis() - ultimoReporteMs >= 1500) {
    enviarEstado();
    ultimoReporteMs = millis();
  }
  delay(8);
}
