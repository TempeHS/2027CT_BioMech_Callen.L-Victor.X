#include "LSM6DS3.h"
#include <Wire.h>

uint32_t totalRuns = 1;
uint16_t diffCheckerDelay = 200;
uint16_t delayPerRun = 1000;

LSM6DS3 myIMU(I2C_MODE, 0x6A);

struct SensorData {float x, y, z;};

SensorData accel = {0,0,0};
SensorData gyro = {0,0,0};

void agXYZ() {
    accel.x = myIMU.readFloatAccelX(), accel.y = myIMU.readFloatAccelY(), accel.z = myIMU.readFloatAccelZ();
    gyro.x = myIMU.readFloatGyroX(), gyro.y = myIMU.readFloatGyroY(), gyro.z = myIMU.readFloatGyroZ();
}

SensorData originalAccel = {0,0,0};
SensorData originalGyro = {0,0,0};

void agOriginalXYZ() {originalAccel = accel; originalGyro = gyro;}

SensorData diffAccel = {0,0,0};
SensorData diffGyro = {0,0,0};

void agDiffXYZ() {
    diffAccel = {originalAccel.x - accel.x, originalAccel.y - accel.y, originalAccel.z - accel.z};
    diffGyro = {originalGyro.x - gyro.x, originalGyro.y - gyro.y, originalGyro.z - gyro.z};
}

enum SensorDataType {
    Accel,
    Original_Accel,
    Diff_Accel,
    Gyro,
    Original_Gyro,
    Diff_Gyro
};

void SensorPrintXYZ(const SensorData& data, SensorDataType type) {
    switch (type) {
        case Accel:          Serial.println("Accelerometer");            break;
        case Gyro:           Serial.println("Gyroscope");                break;

        case Original_Accel: Serial.println("Original Accelerometer");   break;
        case Original_Gyro:  Serial.println("Original Gyroscope");       break;

        case Diff_Accel:     Serial.println("Difference Accelerometer"); break;
        case Diff_Gyro:      Serial.println("Difference Gyroscope");     break;

        default:             Serial.println("SensorDataType Error");     return;
    }

    Serial.print("X: "); Serial.print(data.x);
    Serial.print(" | Y: "); Serial.print(data.y);
    Serial.print(" | Z: "); Serial.println(data.z);
    Serial.println();
}

void SensorPrint(bool updateData, SensorDataType type, bool printValues) {
    SensorData* data = nullptr;
    switch (type) {
        case Accel:          if (updateData) agXYZ();         data = &accel;         break;
        case Gyro:           if (updateData) agXYZ();         data = &gyro;          break;

        case Original_Accel: if (updateData) agOriginalXYZ(); data = &originalAccel; break;
        case Original_Gyro:  if (updateData) agOriginalXYZ(); data = &originalGyro;  break;

        case Diff_Accel:     if (updateData) agDiffXYZ();     data = &diffAccel;     break;
        case Diff_Gyro:      if (updateData) agDiffXYZ();     data = &diffGyro;      break;

        default:             Serial.println("SensorPrint Error.");                   return;
    }
    if (printValues) SensorPrintXYZ(*data, type);
}

void threeMainChange() {
  float changeXa = fabs(diffAccel.x), changeYa = fabs(diffAccel.y), changeZa = fabs(diffAccel.z);
  float changeXg = fabs(diffGyro.x), changeYg = fabs(diffGyro.y), changeZg = fabs(diffGyro.z);

  float maxAccel = max(changeXa, max(changeYa, changeZa));
  float maxGyro = max(changeXg, max(changeYg, changeZg));
  float mainChangesThree = max(maxAccel, maxGyro);
}

void setup() {
    Serial.begin(115200);
    while (!Serial) {};
    if (myIMU.begin() != 0) {
        Serial.println("Connection has Failed.");
        while (true) {}
    } else {
        Serial.println("The sensor has connected suggessfully.");
        agXYZ();
    }
}

void loop() {
    Serial.print("Current Run Count: ");
    Serial.println(totalRuns);

    SensorPrint(true, Original_Accel, true);
    SensorPrint(false, Original_Gyro, true);

    // Delay when checking for diff.
    delay(diffCheckerDelay);

    SensorPrint(true, Accel, true);
    SensorPrint(false, Gyro, true);

    SensorPrint(true, Diff_Accel, true);
    SensorPrint(false, Diff_Gyro, true);

    delay(delayPerRun);

    totalRuns++;
}
