#include <Arduino.h>
#include <Wire.h>
#include <string.h>
#if defined(ARDUINO_ARCH_AVR) && defined(__AVR_ATmega328P__)
#include <Servo.h>

constexpr byte BUZZER = 4;
constexpr byte UP = 5, DOWN = 6, GREEN = 7, YELLOW = 8;
constexpr byte SERVO_PIN = 9, RED = 10;
Servo lift;
#elif defined(ARDUINO_ARCH_ESP32) && defined(CONFIG_IDF_TARGET_ESP32)
#include <esp_arduino_version.h>
#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "Instala esp32 by Espressif Systems 3.x desde Arduino IDE."
#endif
constexpr byte BUZZER = 23;
constexpr byte UP = 25, DOWN = 26, GREEN = 18, YELLOW = 19;
constexpr byte SERVO_PIN = 27, RED = 13, SDA_PIN = 21, SCL_PIN = 22;
constexpr uint8_t PWM_BITS = 14;
bool liftAttached;
#else
#error "Selecciona Arduino Uno R3 (ATmega328P) o ESP32 Dev Module (ESP32 clasico)."
#endif

constexpr byte MPU = 0x68;
constexpr int SERVO_MIN_US = 544, SERVO_MAX_US = 2400;
constexpr float MAX_G = 150.0f, MAX_DEG = 12.0f, FIXED_G = 100.0f;
constexpr float RADIUS_MM[] = {75, 115, 155};
// Primer encendido: verificar sin carga que 115° sube y 65° baja.
constexpr int LOWER_ANGLE = 65, UPPER_ANGLE = 115;
constexpr int START_ANGLE = LOWER_ANGLE;
constexpr unsigned long IMU_TIMEOUT = 160;
constexpr uint16_t MAX_INPUT_G = 999;

float levelAngle, tiltZeroed;
uint16_t enteredMass;
byte station;
int commandAngle = START_ANGLE;
bool massSet, stationSet, leveled, armed, latched, mustRelease, imuConfigured, imuGood;
unsigned long lastIMU, imuTick, imuRetry, stepTick, printTick;

void writeLift(int angle) {
  const int pulseUs = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
#if defined(ARDUINO_ARCH_AVR)
  lift.writeMicroseconds(pulseUs);
#elif defined(ARDUINO_ARCH_ESP32)
  ledcWrite(SERVO_PIN, (uint32_t(pulseUs) * (1UL << PWM_BITS) + 10000) / 20000);
#endif
}

bool enableLift() {
#if defined(ARDUINO_ARCH_AVR)
  if (lift.attached()) return true;
  writeLift(commandAngle);
  lift.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
  return lift.attached();
#elif defined(ARDUINO_ARCH_ESP32)
  if (liftAttached) return true;
  if (!ledcAttach(SERVO_PIN, 50, PWM_BITS)) return false;
  writeLift(commandAngle);
  liftAttached = true;
  return true;
#endif
}

bool writeMpu(byte reg, byte value) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readMpu(byte reg, byte *data, byte size) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, size) != size) return false;
  for (byte i = 0; i < size; ++i) data[i] = Wire.read();
  return true;
}

int16_t wordAt(const byte *data) {
  return static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
}

bool configureMpu() {
  byte id = 0;
  return readMpu(0x75, &id, 1) && id == 0x68 && writeMpu(0x6B, 0x01)
      && writeMpu(0x1A, 0x04) && writeMpu(0x1C, 0x00);
}

void sampleIMU(unsigned long now) {
  if (now - imuTick < 30) return;
  imuTick = now;
  if (!imuConfigured) {
    if (now - imuRetry >= 500) {
      imuRetry = now;
      imuConfigured = configureMpu();
    }
    return;
  }
  byte data[6];
  if (!readMpu(0x3B, data, sizeof(data))) {
    imuGood = imuConfigured = false;
    return;
  }
  const float x = wordAt(data) / 16384.0f;
  const float y = wordAt(data + 2) / 16384.0f;
  const float z = wordAt(data + 4) / 16384.0f;
  const float norm = sqrtf(x*x + y*y + z*z);
  imuGood = norm >= 0.8f && norm <= 1.2f && z > 0.55f;
  if (!imuGood) return;
  const float reading = atan2f(-x, sqrtf(y*y + z*z)) * RAD_TO_DEG;
  levelAngle = (lastIMU && now - lastIMU < IMU_TIMEOUT)
      ? 0.78f * levelAngle + 0.22f * reading : reading;
  lastIMU = now;
}

bool imuHealthy(unsigned long now) {
  return imuGood && now - lastIMU <= IMU_TIMEOUT;
}

float ramp(float value, float start, float end) {
  return constrain((value - start) / (end - start), 0.0f, 1.0f);
}

void memberships(float value, float a, float b, float c, float d, float *result) {
  result[0] = 1.0f - ramp(value, a, b);
  result[1] = min(ramp(value, a, b), 1.0f - ramp(value, c, d));
  result[2] = ramp(value, c, d);
}

float fuzzyRisk(float equivalentG, float tilt) {
  float mass[3], slope[3];
  memberships(equivalentG, 30, 70, 85, 140, mass);
  memberships(tilt, 1, 4, 5, 10, slope);
  const byte rules[3][3] = {{5, 35, 68}, {28, 63, 87}, {63, 87, 100}};
  float numerator = 0, denominator = 0;
  for (byte i = 0; i < 3; ++i) {
    for (byte j = 0; j < 3; ++j) {
      const float weight = min(mass[i], slope[j]);
      numerator += weight * rules[i][j];
      denominator += weight;
    }
  }
  return numerator / denominator;
}

bool parseMass(const char *text, uint16_t &mass) {
  if (text[0] == 'm' && text[1] == ' ') text += 2;
  if (!*text) return false;
  uint16_t value = 0;
  for (; *text; ++text) {
    if (*text < '0' || *text > '9') return false;
    value = value * 10 + (*text - '0');
    if (value > MAX_INPUT_G) return false;
  }
  mass = value;
  return true;
}

void printHelp() {
  Serial.println(F("# r 1/2/3: estacion | 80 o m 80: gramos | n: nivelar"));
  Serial.println(F("# a: armar | x: desarmar y borrar masa | ?: ayuda"));
}

void handleCommand(const char *line, unsigned long now, bool buttonsReleased) {
  if (strcmp(line, "?") == 0) {
    printHelp();
    return;
  }
  if (strcmp(line, "x") == 0) {
    armed = massSet = false;
    Serial.println(F("# Desarmado. Ingresa la masa antes de rearmar."));
    return;
  }
  if (armed) {
    Serial.println(F("# Desarma con x para cambiar la masa o la estacion."));
    return;
  }
  if (line[0] == 'r' && line[1] == ' ' && line[2] >= '1'
      && line[2] <= '3' && line[3] == 0) {
    station = line[2] - '1';
    stationSet = true;
    massSet = false;
    Serial.print(F("# Estacion seleccionada, radio mm: "));
    Serial.println(RADIUS_MM[station], 0);
    return;
  }
  if (strcmp(line, "n") == 0) {
    if (!imuHealthy(now)) {
      Serial.println(F("# MPU6050 sin lectura valida. Revisa la conexion."));
      return;
    }
    tiltZeroed = levelAngle;
    leveled = true;
    Serial.println(F("# Referencia horizontal guardada."));
    return;
  }
  if (strcmp(line, "a") == 0) {
    if (!buttonsReleased || !leveled || !stationSet || !massSet
        || !imuHealthy(now) || fabsf(levelAngle - tiltZeroed) > 2.0f) {
      Serial.println(F("# Para armar: nivelar, elegir estacion, declarar gramos y soltar pulsadores."));
      return;
    }
    if (enteredMass >= MAX_G) {
      Serial.println(F("# Masa en el tope de bloqueo. Retira la carga antes de armar."));
      return;
    }
    if (!enableLift()) {
      Serial.println(F("# No se pudo iniciar la senal de servo."));
      return;
    }
    latched = mustRelease = false;
    armed = true;
    Serial.println(F("# Armado. Verifica que la masa declarada coincide con la carga."));
    return;
  }
  if (parseMass(line, enteredMass)) {
    massSet = true;
    Serial.print(F("# Masa declarada en gramos: "));
    Serial.println(enteredMass);
    return;
  }
  massSet = false;
  Serial.println(F("# Entrada invalida. Ingresa gramos enteros de 0 a 999 o usa ?."));
}

void readCommands(unsigned long now, bool buttonsReleased) {
  static char line[16];
  static byte used;
  static bool overflow;
  // Acota el trabajo por ciclo aunque lleguen datos en forma continua.
  for (byte i = 0; i < 16 && Serial.available(); ++i) {
    const char ch = Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (overflow) {
        if (!armed) massSet = false;
        Serial.println(F("# Comando demasiado largo."));
      } else if (used) {
        line[used] = 0;
        handleCommand(line, now, buttonsReleased);
      }
      overflow = false;
      used = 0;
    } else if (!overflow) {
      if (used < sizeof(line) - 1) line[used++] = ch;
      else overflow = true;
    }
  }
}

void printCSV(unsigned long now, bool healthy, float mass, float tilt, float equivalent,
              float risk, bool fixed, bool fuzzy, bool hard, bool effective) {
  Serial.print(now);
  Serial.print(','); Serial.print(stationSet ? RADIUS_MM[station] : NAN, 0);
  Serial.print(','); Serial.print(mass, 1);
  Serial.print(','); Serial.print(tilt, 2);
  Serial.print(','); Serial.print(equivalent, 1);
  Serial.print(','); Serial.print(risk, 1);
  Serial.print(','); Serial.print(fixed);
  Serial.print(','); Serial.print(fuzzy);
  Serial.print(','); Serial.print(hard);
  Serial.print(','); Serial.print(healthy);
  Serial.print(','); Serial.print(armed);
  Serial.print(','); Serial.print(effective);
  Serial.print(','); Serial.println(commandAngle);
}

void setup() {
  Serial.begin(115200);
#if defined(ARDUINO_ARCH_AVR)
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  Wire.setClock(100000);
#elif defined(ARDUINO_ARCH_ESP32)
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(5);
#endif
  imuConfigured = configureMpu();
  pinMode(UP, INPUT_PULLUP);
  pinMode(DOWN, INPUT_PULLUP);
  pinMode(GREEN, OUTPUT);
  pinMode(YELLOW, OUTPUT);
  pinMode(RED, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  printHelp();
  Serial.println(F("ms,radio_mm,masa_ingresada_g,inclinacion_deg,masa_equiv_g,riesgo,fijo,difuso,tope,datos_validos,armado,bloqueo_efectivo,orden_servo_deg"));
}

void loop() {
  const unsigned long now = millis();
  sampleIMU(now);
  const bool up = digitalRead(UP) == LOW;
  const bool down = digitalRead(DOWN) == LOW;
  readCommands(now, !up && !down);

  const bool tiltValid = leveled && imuHealthy(now);
  const bool healthy = tiltValid && stationSet && massSet;
  const float mass = massSet ? static_cast<float>(enteredMass) : NAN;
  const float tilt = tiltValid ? fabsf(levelAngle - tiltZeroed) : NAN;
  const float equivalent = healthy ? mass * RADIUS_MM[station] / RADIUS_MM[1] : NAN;
  const float risk = healthy ? fuzzyRisk(equivalent, tilt) : NAN;
  const bool fixed = healthy && mass >= FIXED_G;
  const bool fuzzy = healthy && risk >= 65.0f;
  const bool hard = healthy && (mass >= MAX_G || tilt >= MAX_DEG);
  const bool motionEnabled = armed && healthy;
  if (armed && !healthy) {
    latched = true;
    armed = massSet = false;
  }
  if (motionEnabled && (fuzzy || hard)) mustRelease = true;
  if (motionEnabled && !hard && risk <= 55.0f && !up && !down) mustRelease = false;
  const bool effective = !motionEnabled || mustRelease;
  if (motionEnabled && now - stepTick >= 40) {
    stepTick = now;
    if (down && !up && commandAngle > LOWER_ANGLE) writeLift(--commandAngle);
    if (up && !down && !effective && commandAngle < UPPER_ANGLE) writeLift(++commandAngle);
  }
  digitalWrite(RED, latched || (motionEnabled && effective));
  digitalWrite(YELLOW, !latched && (!motionEnabled || (!effective && risk >= 40.0f)));
  digitalWrite(GREEN, motionEnabled && !effective && risk < 40.0f);
  digitalWrite(BUZZER, (latched || (motionEnabled && effective)) && (now % 1000 < 160));
  if (now - printTick >= 250) {
    printTick = now;
    printCSV(now, healthy, mass, tilt, equivalent, risk, fixed, fuzzy, hard, effective);
  }
}
