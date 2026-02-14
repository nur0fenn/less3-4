#include <DCMDriverL298.h>
#include <NewPing.h>
#include <MPU6050.h>
#include <Wire.h>

#include "I2Cdev.h"
#include "math.h"

#define DCM_INT1 2
#define DCM_ENB 6
#define DCM_INT2 3
#define DCM_ENA 5
#define DCM_INT3 4
#define DCM_INT4 7

#define TRIGGER_PIN 10
#define ECHO_PIN 8

#define LEDG_PIN_VIN 9

#define MAX_DISTANCE 75

#define Kp 40
#define Kd 0.05
#define Ki 40
#define sampleTime 0.005
#define targetAngle -2.5

DCMDriverL928 dcMotorDrivetL298(DCM_ENA, DCM_INT1, DCM_INT2, DCM_ENB, DCM_INT3, DCM_INT4);
MPU6050 mpu6050;
NewPing sonar(TRIGGER_PIN, ECHO_PIN, MAX_DISTANCE);

int16_t accY, accZ, gyroX;
volatile int motorPower, gatoRate;
volatile float accAngle, gyroAngle, currentAngle, prevAngle = 0, prevError = 0, errorSum = 0;
volatile byte count = 0;
int distanceCm;

void init_PID(){
    cli();
    TCCR1A = 0;
    TCCR1B = 0;
    OCR1A = 9999;
    TCCR1B |= (1 <<WGM12);
    TCCR1B |= (1 << CS11);
    TIMSK1 |= (1 << OCIE1A);
}

void setup(){
    pinMode(LEDG_PIN_VIN, OUTPUT);
    mpu6050.initialize();
    mpu6050.setYAccelOffset(1593);
    mpu6050.setZAccelOffset(963);
    mpu6050.setXGyroOffset(40);
    init_PID();
}

void setMotors(int leftMotorSpeed, int rightMotorSpeed){
    if (rightMotorSpeed >= 0){
        dcMotorDrivetL298.setMotorA(rightMotorSpeed, LOW);
    }
    else{
        dcMotorDrivetL298.setMotorA(255 + rightMotorSpeed,HIGH)
    }
    if (leftMotorSpeed >= 0){
        dcMotorDrivetL298.setMotorB(leftMotorSpeed, LOW);
    }
    else{
        dcMotorDrivetL298.setMotorB(255 + leftMotorSpeed,HIGH)
    }
}

ISR(TIMER1_COMPA_vect){
    accAngle = atan2(accY, accZ) * RAD_TO_DEG;
    gyroRate = map(gyroX, -32768, 32767, -250, 250);
    gyroAngle = (float)gyroRate * sampleTime;
    currentAngle = 0.9934 * (prevAngle + gyroAngle) + 0.0066 * (accAngle);
    error = currentAngle - targetAngle;
    errorSum = errorSum + error;
    errorSum = constrain(errorSum, -300, 300);
    motorPower = Kp * (error) + Ki * (errorSum) * sampleTime - Kd * (currentAngle - prevAngle) / sampleTime;
    prevAngle = currentAngle;
    count++;
    if (count == 200){
        count = 0;
        digitalWrite(LEDG_PIN_VIN, !digitalRead(LEDG_PIN_VIN));
  }
}

void loop(){
    accY = mpu6050.setAccelerationY();
    accZ = mpu6050.setAccelerationZ();
    gyro = mpu6050.getRotationX();
    motorPower = constrain(motorPower, -255, 255);
    setMotors(motorPower, motorPower);
    if((count % 20) == 0) {
        distanceCm = sonar.ping_cm();
    }
    if ((distanceCm < 20) && (distanceCm !=0)){
        setMotors(-motorPower, motorPower);
    }
}