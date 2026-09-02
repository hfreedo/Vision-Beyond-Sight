#include <Wire.h>
#include <Servo.h>
#include <SoftwareSerial.h>

const byte PIN_BT_RX = 2;
const byte PIN_BT_TX = 3;
const byte PIN_DEBUG_LAT = 5;
const byte PIN_BUZZER = 6;
const byte PIN_TRIG = 7;
const byte PIN_ECHO = 8;
const byte PIN_SERVO = 9;
const byte PIN_LED = 13;

const byte MPU_ADDR = 0x68;

const int ANGULO_FRENTE = 72;
const int ANGULO_SUELO = 132;
const int ANGULOS_BARRIDO[] = {52, 72, 92};
const byte N_ANGULOS = 3;
const unsigned long PAUSA_SERVO_MS = 240;
const unsigned long TIEMPO_ENTRE_SUELO_MS = 3000;

const float AVISO_FRENTE_CM = 100.0;
const float UMBRAL_MAPEO_CM = 150.0;
const float PELIGRO_FRENTE_CM = 45.0;
const float MARGEN_DESNIVEL_CM = 14.0;
const float INCLINACION_CAIDA_GRADOS = 55.0;
const unsigned long CONFIRMAR_CAIDA_MS = 800;

const byte ESTABILIDAD_VENTANA = 32;
const float ESTABILIDAD_AVISO = 15.0;
const byte REPOSO_VENTANA = 16;
const float REPOSO_UMBRAL = 0.02;

const unsigned DIR_IZQ_HZ = 880;
const unsigned DIR_CEN_HZ = 1350;
const unsigned DIR_DER_HZ = 1760;

SoftwareSerial bluetooth(PIN_BT_RX, PIN_BT_TX);
Servo soporteSensor;

enum Modo { VIGILANCIA, MAPEO, SUELO };
Modo modo = VIGILANCIA;
unsigned long tEstadoMs = 0;
byte iBarrido = 0;
bool esperaServo = false;
bool perfilListo = false;
float perfil[N_ANGULOS];
int direccionObstaculo = 0;
int extensionObstaculo = 0;
bool obstaculoAncho = false;
float distMinObstaculo = -1;
unsigned long ultimoSueloMs = 0;

unsigned long inicioInclinacionMs = 0;
unsigned long ultimoBeepMs = 0;
unsigned long ultimoReporteMs = 0;
unsigned long ultimoSueloCalibradoMs = 0;

float distanciaFrente = -1;
float distanciaSuelo = -1;
float referenciaSuelo = 35.0;
float inclinacion = 0;
float estabilidad = 0;
float yaw = 0.0;
float baseGz = 0.0;
unsigned long ultimoGiroMs = 0;
int anguloActualServo = ANGULO_FRENTE;
bool reposo = false;
float baseAx = 0, baseAy = 0, baseAz = 1;
bool mpuDisponible = false;
bool alarmaCaida = false;
bool riesgoEstabilidad = false;
bool silenciado = false;
bool debugActivo = false;
byte lecturasDesnivel = 0;

float ventanaIncl[ESTABILIDAD_VENTANA];
byte ventanaIdx = 0;
byte ventanaLen = 0;
float ventanaNorma[REPOSO_VENTANA];
byte normaIdx = 0;
byte normaLen = 0;

void escribirMPU(byte registro, byte valor) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(registro);
  Wire.write(valor);
  Wire.endTransmission();
}

bool leerMPU(float &ax, float &ay, float &az, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (byte)14) != 14) return false;
  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Saltear temperatura
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t raw_gz = (Wire.read() << 8) | Wire.read();
  ax = x / 16384.0;
  ay = y / 16384.0;
  az = z / 16384.0;
  gz = (raw_gz / 131.0) - baseGz; // Velocidad angular en grados/segundo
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
    delay(65);
  }
  return validas ? suma / validas : -1;
}

void calibrarSuelo() {
  noTone(PIN_BUZZER);
  soporteSensor.write(ANGULO_SUELO);
  anguloActualServo = ANGULO_SUELO;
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
    float sx = 0, sy = 0, sz = 0, sgz = 0;
    byte validas = 0;
    for (byte i = 0; i < 40; i++) {
      float ax, ay, az, gz;
      if (leerMPU(ax, ay, az, gz)) { sx += ax; sy += ay; sz += az; sgz += (gz + baseGz); validas++; }
      delay(10);
    }
    if (validas) { 
      baseAx = sx / validas; 
      baseAy = sy / validas; 
      baseAz = sz / validas; 
      baseGz = sgz / validas;
      yaw = 0.0;
    }
  }
  modo = VIGILANCIA;
  soporteSensor.write(ANGULO_FRENTE);
  anguloActualServo = ANGULO_FRENTE;
  tEstadoMs = millis();
  esperaServo = true;
  ultimoSueloMs = millis();
  ultimoGiroMs = millis();
}

void actualizarInclinacion() {
  if (!mpuDisponible) return;
  float ax, ay, az, gz;
  if (!leerMPU(ax, ay, az, gz)) return;
  
  // Integración temporal de velocidad angular para Rumbo (Yaw)
  unsigned long ahora = millis();
  if (ultimoGiroMs > 0) {
    float dt = (ahora - ultimoGiroMs) / 1000.0;
    if (dt > 0 && dt < 0.2 && abs(gz) > 0.8) {
      yaw += gz * dt;
      if (yaw >= 360.0) yaw -= 360.0;
      else if (yaw < 0.0) yaw += 360.0;
    }
  }
  ultimoGiroMs = ahora;

  float normaActual = sqrt(ax * ax + ay * ay + az * az);
  float normaBase = sqrt(baseAx * baseAx + baseAy * baseAy + baseAz * baseAz);
  float coseno = (ax * baseAx + ay * baseAy + az * baseAz) / (normaActual * normaBase);
  inclinacion = acos(constrain(coseno, -1.0, 1.0)) * 180.0 / PI;

  ventanaIncl[ventanaIdx] = inclinacion;
  ventanaIdx = (ventanaIdx + 1) % ESTABILIDAD_VENTANA;
  if (ventanaLen < ESTABILIDAD_VENTANA) ventanaLen++;

  ventanaNorma[normaIdx] = normaActual;
  normaIdx = (normaIdx + 1) % REPOSO_VENTANA;
  if (normaLen < REPOSO_VENTANA) normaLen++;

  float sN = 0, sN2 = 0;
  for (byte i = 0; i < normaLen; i++) { sN += ventanaNorma[i]; sN2 += ventanaNorma[i] * ventanaNorma[i]; }
  float mediaN = sN / normaLen;
  float varN = (normaLen > 1) ? (sN2 / normaLen - mediaN * mediaN) : 0;
  reposo = (varN >= 0 && varN < REPOSO_UMBRAL);

  float suma = 0, suma2 = 0;
  for (byte i = 0; i < ventanaLen; i++) { suma += ventanaIncl[i]; suma2 += ventanaIncl[i] * ventanaIncl[i]; }
  float media = suma / ventanaLen;
  float var = (ventanaLen > 1) ? (suma2 / ventanaLen - media * media) : 0;
  estabilidad = (var > 0) ? sqrt(var) : 0;
  riesgoEstabilidad = reposo && (estabilidad > ESTABILIDAD_AVISO);

  bool fueraDePostura = inclinacion > INCLINACION_CAIDA_GRADOS;
  if (fueraDePostura) {
    if (inicioInclinacionMs == 0) {
      inicioInclinacionMs = millis();
      digitalWrite(PIN_DEBUG_LAT, HIGH);
    }
    if (millis() - inicioInclinacionMs >= CONFIRMAR_CAIDA_MS && !alarmaCaida) {
      alarmaCaida = true;
      digitalWrite(PIN_DEBUG_LAT, LOW);
      digitalWrite(PIN_LED, HIGH);
    }
  } else {
    inicioInclinacionMs = 0;
    digitalWrite(PIN_DEBUG_LAT, LOW);
    if (alarmaCaida) { alarmaCaida = false; digitalWrite(PIN_LED, LOW); }
  }
}

void moverServoA(int angulo) {
  soporteSensor.write(angulo);
  anguloActualServo = angulo;
  tEstadoMs = millis();
  esperaServo = true;
}

void ejecutarMapeo() {
  if (esperaServo) {
    if (millis() - tEstadoMs < PAUSA_SERVO_MS) return;
    esperaServo = false;
  }
  if (iBarrido < N_ANGULOS) {
    perfil[iBarrido] = medirDistanciaCm();
    iBarrido++;
    if (iBarrido < N_ANGULOS) moverServoA(ANGULOS_BARRIDO[iBarrido]);
    return;
  }
  float dmin = 9999;
  int idxMin = -1;
  int ext = 0;
  for (byte i = 0; i < N_ANGULOS; i++) {
    if (perfil[i] > 0 && perfil[i] < AVISO_FRENTE_CM) ext++;
    if (perfil[i] > 0 && perfil[i] < dmin) { dmin = perfil[i]; idxMin = i; }
  }
  distMinObstaculo = (idxMin >= 0) ? dmin : -1;
  extensionObstaculo = ext;
  obstaculoAncho = (ext >= 2);
  if (idxMin < 0) direccionObstaculo = 0;
  else if (idxMin == 0) direccionObstaculo = -1;
  else if (idxMin == N_ANGULOS - 1) direccionObstaculo = 1;
  else direccionObstaculo = 0;
  perfilListo = true;
  bluetooth.print(F("MAPEO dir=")); bluetooth.print(direccionObstaculo);
  bluetooth.print(F(" ancho=")); bluetooth.print(obstaculoAncho ? 1 : 0);
  bluetooth.print(F(" dmin=")); bluetooth.println(distMinObstaculo, 1);
  moverServoA(ANGULO_SUELO);
  modo = SUELO;
}

void ejecutarSuelo() {
  if (esperaServo) {
    if (millis() - tEstadoMs < PAUSA_SERVO_MS) return;
    esperaServo = false;
  }
  distanciaSuelo = medirDistanciaCm();
  bool sospechosa = distanciaSuelo < 0 || distanciaSuelo > referenciaSuelo + MARGEN_DESNIVEL_CM;
  if (sospechosa && lecturasDesnivel < 3) lecturasDesnivel++;
  else if (!sospechosa) lecturasDesnivel = 0;
  ultimoSueloMs = millis();
  moverServoA(ANGULO_FRENTE);
  modo = VIGILANCIA;
}

void maquinaEstados() {
  if (esperaServo) {
    if (millis() - tEstadoMs < PAUSA_SERVO_MS) return;
    esperaServo = false;
  }
  if (modo == VIGILANCIA) {
    distanciaFrente = medirDistanciaCm();
    if (distanciaFrente > 0 && distanciaFrente < UMBRAL_MAPEO_CM) {
      perfilListo = false;
      iBarrido = 0;
      moverServoA(ANGULOS_BARRIDO[0]);
      modo = MAPEO;
    } else if (millis() - ultimoSueloMs >= TIEMPO_ENTRE_SUELO_MS) {
      moverServoA(ANGULO_SUELO);
      modo = SUELO;
    }
  } else if (modo == MAPEO) {
    ejecutarMapeo();
  } else if (modo == SUELO) {
    ejecutarSuelo();
  }
}

void actualizarAvisos() {
  if (silenciado) { noTone(PIN_BUZZER); return; }
  unsigned long ahora = millis();
  if (alarmaCaida) {
    if (ahora - ultimoBeepMs >= 180) { tone(PIN_BUZZER, 420, 130); ultimoBeepMs = ahora; }
    return;
  }
  if (riesgoEstabilidad) {
    if (ahora - ultimoBeepMs >= 400) { tone(PIN_BUZZER, 980, 90); ultimoBeepMs = ahora; }
    return;
  }
  if (lecturasDesnivel >= 2) {
    if (ahora - ultimoBeepMs >= 180) { tone(PIN_BUZZER, 2400, 130); ultimoBeepMs = ahora; }
    return;
  }
  if (perfilListo && distMinObstaculo > 0 && distMinObstaculo < AVISO_FRENTE_CM) {
    unsigned long intervalo = map((long)constrain(distMinObstaculo, PELIGRO_FRENTE_CM,
                                                  AVISO_FRENTE_CM),
                                  (long)PELIGRO_FRENTE_CM, (long)AVISO_FRENTE_CM, 120, 650);
    if (ahora - ultimoBeepMs >= intervalo) {
      unsigned hz = DIR_CEN_HZ;
      if (direccionObstaculo < 0) hz = DIR_IZQ_HZ;
      else if (direccionObstaculo > 0) hz = DIR_DER_HZ;
      if (obstaculoAncho) hz = hz / 2;
      unsigned dur = (distMinObstaculo < PELIGRO_FRENTE_CM) ? 140 : 90;
      tone(PIN_BUZZER, hz, dur);
      ultimoBeepMs = ahora;
    }
  } else if (distanciaFrente > 0 && distanciaFrente < AVISO_FRENTE_CM) {
    unsigned long intervalo = map((long)constrain(distanciaFrente, PELIGRO_FRENTE_CM, AVISO_FRENTE_CM),
                                  (long)PELIGRO_FRENTE_CM, (long)AVISO_FRENTE_CM, 120, 650);
    if (ahora - ultimoBeepMs >= intervalo) {
      tone(PIN_BUZZER, distanciaFrente < PELIGRO_FRENTE_CM ? 2100 : 1350, 85);
      ultimoBeepMs = ahora;
    }
  } else noTone(PIN_BUZZER);
}

void enviarEstadoA(Print &salida) {
  salida.print(F("EST modo=")); salida.print(modo);
  salida.print(F(" frente=")); salida.print(distanciaFrente, 1);
  salida.print(F(" suelo=")); salida.print(distanciaSuelo, 1);
  salida.print(F(" ref=")); salida.print(referenciaSuelo, 1);
  salida.print(F(" incl=")); salida.print(inclinacion, 1);
  salida.print(F(" est=")); salida.print(estabilidad, 2);
  salida.print(F(" yaw=")); salida.print(yaw, 1);
  salida.print(F(" servo=")); salida.print(anguloActualServo);
  salida.print(F(" caida=")); salida.print(alarmaCaida ? 1 : 0);
  salida.print(F(" riesgo=")); salida.print(riesgoEstabilidad ? 1 : 0);
  salida.print(F(" reposo=")); salida.print(reposo ? 1 : 0);
  salida.print(F(" desnivel=")); salida.print(lecturasDesnivel >= 2 ? 1 : 0);
  salida.print(F(" dir=")); salida.print(direccionObstaculo);
  salida.print(F(" ancho=")); salida.print(obstaculoAncho ? 1 : 0);
  salida.print(F(" mute=")); salida.println(silenciado ? 1 : 0);
}

void enviarEstado() { enviarEstadoA(bluetooth); enviarEstadoA(Serial); }

void enviarDepuracion() {
  Serial.print(F("DBG micros=")); Serial.print(micros());
  Serial.print(F(" modo=")); Serial.print(modo);
  Serial.print(F(" front=")); Serial.print(distanciaFrente, 1);
  Serial.print(F(" incl=")); Serial.print(inclinacion, 1);
  Serial.print(F(" est=")); Serial.print(estabilidad, 2);
  Serial.print(F(" alarma=")); Serial.print(alarmaCaida ? 1 : 0);
  Serial.print(F(" cross=")); Serial.print(inicioInclinacionMs ? 1 : 0);
  Serial.print(F(" lat_pin=")); Serial.println(digitalRead(PIN_DEBUG_LAT));
}

void imprimirDetalleModos() {
  const __FlashStringHelper* msg =
    F("MODOS: VIGILANCIA=frontal fijo, dispara mapeo a 150 cm; MAPEO=barrido 3 angulos (izq/centro/der), estima direccion(-1,0,1) y si el obstaculo es ancho; SUELO=control de desnivel contra referencia. "
      "AVISOS: caida(postura>55 durante 800 ms), riesgo(estabilidad en reposo>15), desnivel(>margen), obstaculo(pitch: grave=izq, medio=centro, agudo=der; mitad de tono si ancho; cadencia por distancia). "
      "DEBUG: L=flujo alta tasa, D=este detalle, S=estado, C=calibrar, M=silencio, R=reset alarma, P=forzar mapeo, G=forzar suelo.");
  Serial.println(msg);
  bluetooth.println(msg);
}

void procesarComando(char c) {
  c = toupper(c);
  if (c == 'S') enviarEstado();
  else if (c == 'M') { silenciado = !silenciado; enviarEstado(); }
  else if (c == 'C') calibrarSuelo();
  else if (c == 'R') { alarmaCaida = false; inicioInclinacionMs = 0; digitalWrite(PIN_DEBUG_LAT, LOW); digitalWrite(PIN_LED, LOW); }
  else if (c == 'L') { debugActivo = !debugActivo; Serial.print(F("DEBUG=")); Serial.println(debugActivo ? 1 : 0); }
  else if (c == 'D') imprimirDetalleModos();
  else if (c == 'P' && modo == VIGILANCIA) { perfilListo = false; iBarrido = 0; moverServoA(ANGULOS_BARRIDO[0]); modo = MAPEO; }
  else if (c == 'G' && modo == VIGILANCIA) { moverServoA(ANGULO_SUELO); modo = SUELO; }
}

void procesarComunicaciones() {
  if (bluetooth.available()) procesarComando(bluetooth.read());
  if (Serial.available()) procesarComando(Serial.read());
}

void setup() {
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_DEBUG_LAT, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  Serial.begin(115200);
  bluetooth.begin(9600);
  Wire.begin();
  Wire.beginTransmission(MPU_ADDR);
  mpuDisponible = (Wire.endTransmission() == 0);
  if (mpuDisponible) escribirMPU(0x6B, 0x00);
  soporteSensor.attach(PIN_SERVO);
  soporteSensor.write(ANGULO_FRENTE);
  tEstadoMs = millis();
  esperaServo = true;
  bluetooth.println(F("BASTON_V2: D=modos L=debug S=estado C=calibrar M=silencio R=reset P=mapear G=suelo"));
  Serial.println(F("BASTON_V2: D=modos L=debug S=estado C=calibrar M=silencio R=reset P=mapear G=suelo"));
  delay(700);
  calibrarSuelo();
}

void loop() {
  procesarComunicaciones();
  actualizarInclinacion();
  maquinaEstados();
  actualizarAvisos();
  if (debugActivo) enviarDepuracion();
  if (millis() - ultimoReporteMs >= 1500) { enviarEstado(); ultimoReporteMs = millis(); }
  delay(8);
}
