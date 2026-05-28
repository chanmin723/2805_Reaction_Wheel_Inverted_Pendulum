#include <Arduino.h>
#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>
#include "encoders/mt6816/MagneticSensorMT6816.h"
#include "mpu6050.h"

SPIClass SPI_2(PB15, PB14, PB13);
#define CS_PIN PB1
MagneticSensorMT6816 sensor = MagneticSensorMT6816(CS_PIN);

BLDCMotor motor = BLDCMotor(7); 
BLDCDriver3PWM driver = BLDCDriver3PWM(6, 10, 5, 8);

unsigned long print_prev_time = 0;
unsigned long prev_time = 0;

double current_roll = 0.0;
double prev_roll = 0.0;
double prev_error = 0;
double error_sum = 0;
double prev_d_term = 0.0;

#define dt 10   // ms
#define cf_alpha 0.96
#define lpf_alpha  0.1

float kp = 1.2;
float ki = 0;
float kd = 0.02;
Commander command = Commander(Serial);
void do_Kp(char* cmd) { command.scalar(&kp, cmd); }
void do_Ki(char* cmd) { command.scalar(&ki, cmd); }
void do_Kd(char* cmd) { command.scalar(&kd, cmd); }

double updateIMU();
double motorPID(double current_roll);

void setup() {
    Serial.begin(115200);
    // SimpleFOCDebug::enable(&Serial);
    while (!Serial) delay(10);

    Wire.begin();
    initMPU();
    delay(500);

    sensor.init(&SPI_2);
    motor.linkSensor(&sensor);

    driver.voltage_power_supply = 12.0;
    driver.init();
    motor.linkDriver(&driver);

    motor.voltage_sensor_align = 5.0;
    motor.voltage_limit = 12.0; 
    motor.velocity_limit = 200.0;
    
    motor.controller = MotionControlType::torque;

    Serial.println("FOC Initializing...");
    motor.init();
    motor.initFOC();
    
    motor.target = 0;

    MPUData data = getRoll();
    prev_roll = data.roll;

    command.add('P', do_Kp, "Kp");
    command.add('I', do_Ki, "Ki");
    command.add('D', do_Kd, "Kd");

    delay(1000);
    prev_time = micros();
}

void loop() {
    motor.loopFOC();
    motor.move();
    command.run();

    if (micros() - prev_time > dt * 1000) {
        prev_time = micros();
        current_roll = updateIMU();

        if (current_roll < -32 || current_roll > 32){
            motor.move(0.0);
            error_sum = 0;
            prev_error = 0;
            return;
        }

        double motor_voltage = motorPID(current_roll);
        motor.target = motor_voltage;
    }

    if (millis() - print_prev_time > 100) { 
        print_prev_time = millis();

        Serial.print(">Roll: ");
        Serial.println(current_roll, 2);
        Serial.print(">Volt: ");
        Serial.println(motor.target, 2); 
        Serial.print(">W: ");
        Serial.println(motor.shaft_velocity, 2); 
    }
}

/* Complementary Filter */
double updateIMU() {
    MPUData data = getRoll();
    double current_roll = cf_alpha * (prev_roll + data.gx * (dt / 1000.0)) + (1 - cf_alpha) * data.roll;
    prev_roll = current_roll;
    return current_roll;
}

/* PID Controller*/
double motorPID(double current_roll) {
    double error = 0 - current_roll;

    double p_term = kp * error;

    error_sum += error * (dt / 1000.0);
    double i_term = ki * error_sum;

    double raw_d_term = kd * (error - prev_error) / (dt / 1000.0);
    prev_error = error;

    double d_term = (lpf_alpha * raw_d_term) + ((1.0 - lpf_alpha) * prev_d_term);
    prev_d_term = d_term;

    return p_term + i_term + d_term;
}