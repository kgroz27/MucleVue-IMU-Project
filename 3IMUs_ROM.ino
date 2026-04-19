#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <EEPROM.h>

#define TCA_ADDR 0x70

// ===== QUAT STRUCT =====
struct Quat {
  float w, x, y, z;
};

// ===== FUNCTION DECLARATIONS =====
Quat getQuat(Adafruit_BNO055 &bno, uint8_t channel);
Quat quatMultiply(Quat a, Quat b);
Quat quatConjugate(Quat q);
void tcaSelect(uint8_t i);

// ===== IMUs =====
Adafruit_BNO055 bno0 = Adafruit_BNO055(55, 0x28); // Sternum
Adafruit_BNO055 bno1 = Adafruit_BNO055(56, 0x28); // Scapula
Adafruit_BNO055 bno2 = Adafruit_BNO055(57, 0x28); // Bicep

#define EEPROM_FLAG_ADDR 0
#define EEPROM_DATA_ADDR 10

adafruit_bno055_offsets_t offsets0;
adafruit_bno055_offsets_t offsets1;
adafruit_bno055_offsets_t offsets2;

// ===== GLOBALS =====
Quat q_offset[3];
bool isZeroed = false;
unsigned long startTime;

// ===== MUX SELECT =====
void tcaSelect(uint8_t i) {
  if (i > 7) return;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << i);
  Wire.endTransmission();
}

// ===== LOAD CALIBRATION =====
bool loadOffsets() {
  if (EEPROM.read(EEPROM_FLAG_ADDR) != 0xAA) return false;

  EEPROM.get(EEPROM_DATA_ADDR, offsets0);
  EEPROM.get(EEPROM_DATA_ADDR + sizeof(offsets0), offsets1);
  EEPROM.get(EEPROM_DATA_ADDR + 2*sizeof(offsets0), offsets2);

  tcaSelect(0); bno0.setSensorOffsets(offsets0);
  tcaSelect(1); bno1.setSensorOffsets(offsets1);
  tcaSelect(2); bno2.setSensorOffsets(offsets2);

  Serial.println("Calibration loaded.");
  return true;
}

// ===== GET QUAT =====
Quat getQuat(Adafruit_BNO055 &bno, uint8_t channel) {
  tcaSelect(channel);
  imu::Quaternion q = bno.getQuat();
  return {q.w(), q.x(), q.y(), q.z()};
}

// ===== QUAT MULTIPLY =====
Quat quatMultiply(Quat a, Quat b) {
  return {
    a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
    a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
    a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
    a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
  };
}

// ===== QUAT CONJUGATE =====
Quat quatConjugate(Quat q) {
  return {q.w, -q.x, -q.y, -q.z};
}

// ===== SETUP =====
void setup() {
  Serial.begin(115200);
  Wire.begin();
  delay(1000);

  // Initialize IMUs
  tcaSelect(0);
  if (!bno0.begin()) { Serial.println("IMU0 fail"); while(1); }

  tcaSelect(1);
  if (!bno1.begin()) { Serial.println("IMU1 fail"); while(1); }

  tcaSelect(2);
  if (!bno2.begin()) { Serial.println("IMU2 fail"); while(1); }

  delay(1000);

  tcaSelect(0); bno0.setExtCrystalUse(true);
  tcaSelect(1); bno1.setExtCrystalUse(true);
  tcaSelect(2); bno2.setExtCrystalUse(true);

  // Load calibration
  if (!loadOffsets()) {
    Serial.println("⚠️ No calibration found! Run calibration script first.");
    while(1);
  }

  Serial.println("Hold neutral position for 3 seconds...");
  startTime = millis();
}

// ===== LOOP =====
void loop() {
  Quat q[3];

  // Read IMUs
  q[0] = getQuat(bno0, 0);
  q[1] = getQuat(bno1, 1);
  q[2] = getQuat(bno2, 2);

  // ===== UPDATED ZEROING (AVERAGING) =====
  if (!isZeroed) {
    if (millis() - startTime < 3000) {

      static Quat accum[3] = {{0,0,0,0},{0,0,0,0},{0,0,0,0}};
      static int count = 0;

      for (int i = 0; i < 3; i++) {
        accum[i].w += q[i].w;
        accum[i].x += q[i].x;
        accum[i].y += q[i].y;
        accum[i].z += q[i].z;
      }

      count++;

      // Compute average offset continuously
      for (int i = 0; i < 3; i++) {
        Quat avg = {
          accum[i].w / count,
          accum[i].x / count,
          accum[i].y / count,
          accum[i].z / count
        };
        q_offset[i] = quatConjugate(avg);
      }

      Serial.println("ZEROING...");
      delay(50);
      return;

    } else {
      isZeroed = true;
      Serial.println("ZERO COMPLETE");
    }
  }

  // Apply zero offset
  Quat q_corr[3];
  for (int i = 0; i < 3; i++) {
    q_corr[i] = quatMultiply(q_offset[i], q[i]);
  }

  // ===== OUTPUT CSV =====
  for (int i = 0; i < 3; i++) {
    Serial.print(q_corr[i].w); Serial.print(",");
    Serial.print(q_corr[i].x); Serial.print(",");
    Serial.print(q_corr[i].y); Serial.print(",");
    Serial.print(q_corr[i].z);

    if (i < 2) Serial.print(",");
  }

  Serial.println();

  delay(20); // ~50 Hz
}