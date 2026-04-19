#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <EEPROM.h>

#define TCA_ADDR 0x70

void tcaSelect(uint8_t i) {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << i);
  Wire.endTransmission();
}

// All IMUs now share 0x28
Adafruit_BNO055 bno0 = Adafruit_BNO055(55, 0x28);
Adafruit_BNO055 bno1 = Adafruit_BNO055(56, 0x28);
Adafruit_BNO055 bno2 = Adafruit_BNO055(57, 0x28);

#define EEPROM_FLAG_ADDR 0
#define EEPROM_DATA_ADDR 10

adafruit_bno055_offsets_t offsets0;
adafruit_bno055_offsets_t offsets1;
adafruit_bno055_offsets_t offsets2;

void clearEEPROM() {
  EEPROM.write(EEPROM_FLAG_ADDR, 0x00);
  Serial.println("EEPROM cleared. Calibration will restart.");
}

bool loadOffsets() {
  if (EEPROM.read(EEPROM_FLAG_ADDR) != 0xAA) return false;

  EEPROM.get(EEPROM_DATA_ADDR, offsets0);
  EEPROM.get(EEPROM_DATA_ADDR + sizeof(offsets0), offsets1);
  EEPROM.get(EEPROM_DATA_ADDR + 2*sizeof(offsets0), offsets2);

  tcaSelect(0); bno0.setSensorOffsets(offsets0);
  tcaSelect(1); bno1.setSensorOffsets(offsets1);
  tcaSelect(2); bno2.setSensorOffsets(offsets2);

  Serial.println("Calibration loaded from EEPROM.");
  return true;
}

void saveOffsets() {
  tcaSelect(0); bno0.getSensorOffsets(offsets0);
  tcaSelect(1); bno1.getSensorOffsets(offsets1);
  tcaSelect(2); bno2.getSensorOffsets(offsets2);

  EEPROM.put(EEPROM_DATA_ADDR, offsets0);
  EEPROM.put(EEPROM_DATA_ADDR + sizeof(offsets0), offsets1);
  EEPROM.put(EEPROM_DATA_ADDR + 2*sizeof(offsets0), offsets2);

  EEPROM.write(EEPROM_FLAG_ADDR, 0xAA);

  Serial.println("Calibration saved to EEPROM.");
}

void calibrateIMU(Adafruit_BNO055 &bno, uint8_t channel, const char* name) {
  uint8_t sys, gyro, accel, mag;

  Serial.println("\n=================================");
  Serial.print("Calibrating "); Serial.println(name);
  Serial.println("Mag: figure-8 motion");
  Serial.println("Accel: 6 positions");
  Serial.println("Gyro: stay still");
  Serial.println("=================================\n");

  while (true) {
    tcaSelect(channel);
    bno.getCalibration(&sys, &gyro, &accel, &mag);

    Serial.print(name);
    Serial.print(" | SYS:"); Serial.print(sys);
    Serial.print(" G:"); Serial.print(gyro);
    Serial.print(" A:"); Serial.print(accel);
    Serial.print(" M:"); Serial.println(mag);

    if (sys == 3 && gyro == 3 && accel == 3 && mag == 3) {
      Serial.print(name);
      Serial.println(" calibrated!\n");
      break;
    }

    delay(1000);
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  delay(1000);

  // Initialize each IMU on its mux channel
  tcaSelect(0);
  if (!bno0.begin()) { Serial.println("IMU0 not detected"); while(1); }

  tcaSelect(1);
  if (!bno1.begin()) { Serial.println("IMU1 not detected"); while(1); }

  tcaSelect(2);
  if (!bno2.begin()) { Serial.println("IMU2 not detected"); while(1); }

  delay(1000);

  tcaSelect(0); bno0.setExtCrystalUse(true);
  tcaSelect(1); bno1.setExtCrystalUse(true);
  tcaSelect(2); bno2.setExtCrystalUse(true);

  Serial.println("Send 'r' within 5 seconds to recalibrate.");
  delay(5000);

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r') {
      clearEEPROM();
    }
  }

  if (!loadOffsets()) {
    calibrateIMU(bno0, 0, "IMU0 (Sternum)");
    calibrateIMU(bno1, 1, "IMU1 (Scapula)");
    calibrateIMU(bno2, 2, "IMU2 (Bicep)");
    saveOffsets();
  }

  Serial.println("Calibration finished.");
}

void loop() {}