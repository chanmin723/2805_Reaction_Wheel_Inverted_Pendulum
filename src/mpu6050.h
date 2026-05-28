#pragma once
#include <Arduino.h>
#include <Wire.h>

struct MPUData {
    double roll;
    double gx;
};

void initMPU();
MPUData getRoll();