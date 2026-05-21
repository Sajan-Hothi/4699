#include <pigpio.h>
#include <iostream>
#include <thread>
#include <chrono>
#include "Motor.h"

// ---------- MOTOR PINS ----------
#define STBY 17
#define PWMA 18
#define AIN1 23
#define AIN2 24
#define PWMB 13
#define BIN1 27
#define BIN2 22

// ---------- SERVO PINS ----------
#define SERVO_LEFT   19
#define SERVO_RIGHT  26

// ---------- SERVO LIMITS ----------
#define SERVO_MIN    1450
#define SERVO_MAX    1650
#define SERVO_CENTER 1500
#define SERVO_STEP   50

// ---------- DRIVE SPEEDS ----------
#define DRIVE_SPEED  120
#define TURN_SPEED    65

// ---------- SEQUENCE TUNING ----------
#define PICKUP_DRIVE_MS    500  // forward scoop duration
#define PICKUP_SETTLE_MS   300  // pause between steps
#define DEPOSIT_BACKUP_MS  1000  // how far to back out after depositing

CMotor::CMotor()
{
    if (gpioInitialise() < 0) {
        std::cout << "pigpio init failed\n";
        return;
    }
    gpioSetMode(STBY, PI_OUTPUT);
    gpioSetMode(PWMA, PI_OUTPUT);
    gpioSetMode(AIN1, PI_OUTPUT);
    gpioSetMode(AIN2, PI_OUTPUT);
    gpioSetMode(PWMB, PI_OUTPUT);
    gpioSetMode(BIN1, PI_OUTPUT);
    gpioSetMode(BIN2, PI_OUTPUT);
    gpioSetPWMrange(PWMA, 255);
    gpioSetPWMrange(PWMB, 255);
    gpioWrite(STBY, 1);
    gpioSetMode(SERVO_LEFT,  PI_OUTPUT);
    gpioSetMode(SERVO_RIGHT, PI_OUTPUT);
    _fork_pos = SERVO_CENTER;
    setForkPosition(_fork_pos);
}

CMotor::~CMotor()
{
    stop();
    setForkPosition(SERVO_CENTER);
    gpioWrite(STBY, 0);
    gpioServo(SERVO_LEFT,  0);
    gpioServo(SERVO_RIGHT, 0);
    gpioTerminate();
}

// ---------- DRIVE ----------
void CMotor::rightMotor(int dir, int speed)
{
    if      (dir ==  1) { gpioWrite(AIN1, 1); gpioWrite(AIN2, 0); }
    else if (dir == -1) { gpioWrite(AIN1, 0); gpioWrite(AIN2, 1); }
    else                { gpioWrite(AIN1, 0); gpioWrite(AIN2, 0); }
    gpioPWM(PWMA, speed);
}

void CMotor::leftMotor(int dir, int speed)
{
    if      (dir ==  1) { gpioWrite(BIN1, 0); gpioWrite(BIN2, 1); }
    else if (dir == -1) { gpioWrite(BIN1, 1); gpioWrite(BIN2, 0); }
    else                { gpioWrite(BIN1, 0); gpioWrite(BIN2, 0); }
    gpioPWM(PWMB, speed);
}

void CMotor::forward()  { rightMotor( 1, DRIVE_SPEED); leftMotor( 1, DRIVE_SPEED); }
void CMotor::backward() { rightMotor(-1, DRIVE_SPEED); leftMotor(-1, DRIVE_SPEED); }
void CMotor::left()     { rightMotor( 1, TURN_SPEED);  leftMotor(-1, TURN_SPEED);  }
void CMotor::right()    { rightMotor(-1, TURN_SPEED);  leftMotor( 1, TURN_SPEED);  }
void CMotor::stop()     { rightMotor( 0, 0);            leftMotor( 0, 0);           }

// ---------- FORKLIFT ----------
void CMotor::setForkPosition(int pos)
{
    if (pos < SERVO_MIN) pos = SERVO_MIN;
    if (pos > SERVO_MAX) pos = SERVO_MAX;
    _fork_pos = pos;
    gpioServo(SERVO_LEFT,  _fork_pos);
    gpioServo(SERVO_RIGHT, 3000 - _fork_pos); // mirrored
}

void CMotor::forkUpStep()   { setForkPosition(_fork_pos + SERVO_STEP); }
void CMotor::forkDownStep() { setForkPosition(_fork_pos - SERVO_STEP); }
void CMotor::forkCenter()   { setForkPosition(SERVO_CENTER); }

// ---------- PICKUP SEQUENCE ----------
void CMotor::pickupSequence()
{
    std::cout << "Pickup: lowering forks\n";
    setForkPosition(SERVO_MIN);
    std::this_thread::sleep_for(std::chrono::milliseconds(PICKUP_SETTLE_MS));

    std::cout << "Pickup: scooping forward\n";
    forward();
    std::this_thread::sleep_for(std::chrono::milliseconds(PICKUP_DRIVE_MS));
    stop();

    std::cout << "Pickup: lifting forks\n";
    setForkPosition(1600);
    std::this_thread::sleep_for(std::chrono::milliseconds(PICKUP_SETTLE_MS));

    std::cout << "Pickup: complete\n";
}

// ---------- DEPOSIT SEQUENCE ----------
void CMotor::depositSequence()
{
    std::cout << "Deposit: lowering forks\n";
    setForkPosition(SERVO_MIN);
    std::this_thread::sleep_for(std::chrono::milliseconds(PICKUP_SETTLE_MS));


    forward();
    std::this_thread::sleep_for(std::chrono::milliseconds(1600));
    stop();

    std::cout << "Deposit: backing out\n";
    backward();
    std::this_thread::sleep_for(std::chrono::milliseconds(DEPOSIT_BACKUP_MS));
    stop();

    std::cout << "Deposit: complete\n";
}

// ---------- PUBLIC WHEEL WRAPPERS ----------
void CMotor::leftMotorPublic (int dir, int speed) { leftMotor (dir, speed); }
void CMotor::rightMotorPublic(int dir, int speed) { rightMotor(dir, speed); }
