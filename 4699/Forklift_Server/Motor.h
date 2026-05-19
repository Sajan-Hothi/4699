#ifndef MOTOR_H
#define MOTOR_H

class CMotor
{
public:
    CMotor();
    ~CMotor();

    // Drive
    void forward();
    void backward();
    void left();
    void right();
    void stop();

    // Individual wheel control for auto alignment
    void leftMotorPublic (int dir, int speed);
    void rightMotorPublic(int dir, int speed);

    // Forklift
    void forkUpStep();
    void forkDownStep();
    void forkCenter();

    // Sequences
    void pickupSequence();
    void depositSequence();

private:
    void rightMotor(int dir, int speed);
    void leftMotor (int dir, int speed);
    void setForkPosition(int pos);

    int _fork_pos;
};
#endif
