#include "mpu6050.h"

void initMPU() {
    Wire.beginTransmission(0x68);
    Wire.write(0x6B);
    Wire.write(0);
    Wire.endTransmission(true);
}

MPUData getRoll() {
    Wire.beginTransmission(0x68);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(0x68, 10, true);

    Wire.read();
    Wire.read();
    int16_t ay = Wire.read() << 8 | Wire.read();
    int16_t az = Wire.read() << 8 | Wire.read();
    Wire.read();
    Wire.read();
    int16_t gx = Wire.read() << 8 | Wire.read();

    float roll = atan2(ay, az) * 180.0 / PI;
    if (roll < 0) roll = -180 - roll;
    else roll = 180 - roll;

    return {roll ,( -1 * gx / 131.0) - 2.09};
}