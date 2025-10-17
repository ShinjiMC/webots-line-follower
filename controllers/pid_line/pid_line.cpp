#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/DistanceSensor.hpp>
#include <iostream>
#include <algorithm>
#include <iomanip>

#define TIME_STEP 64

using namespace webots;
using namespace std;

// --------------------- PID ---------------------
double last_error = 0, integral = 0;
double kp = 0.18, ki = 0.00005, kd = 1.0;

double pid(double error)
{
    integral += error;
    double derivative = error - last_error;
    double output = (kp * error) + (ki * integral) + (kd * derivative);
    last_error = error;
    return output;
}

// --------------------- Movimiento ---------------------
void applyWheelSpeeds(Motor *wheels[4], double leftSpeed, double rightSpeed)
{
    leftSpeed = max(-10.0, min(10.0, leftSpeed));
    rightSpeed = max(-10.0, min(10.0, rightSpeed));
    wheels[0]->setVelocity(leftSpeed);
    wheels[2]->setVelocity(leftSpeed);
    wheels[1]->setVelocity(rightSpeed);
    wheels[3]->setVelocity(rightSpeed);
}

// --------------------- Inicialización ---------------------
void initMotors(Robot *robot, Motor *wheels[4])
{
    const char *wheelNames[4] = {"wheel1", "wheel2", "wheel3", "wheel4"};
    for (int i = 0; i < 4; i++)
    {
        wheels[i] = robot->getMotor(wheelNames[i]);
        wheels[i]->setPosition(INFINITY);
        wheels[i]->setVelocity(0.0);
    }
}

void initSensors(Robot *robot, DistanceSensor *ir[3])
{
    const char *irNames[3] = {"ls_left", "ls_mid", "ls_right"};
    for (int i = 0; i < 3; i++)
    {
        ir[i] = robot->getDistanceSensor(irNames[i]);
        ir[i]->enable(TIME_STEP);
    }
}

// --------------------- Lectura de sensores ---------------------
void readSensors(DistanceSensor *ir[3], double &left, double &mid, double &right,
                 bool &leftBlack, bool &midBlack, bool &rightBlack, double threshold)
{
    left = ir[0]->getValue();
    mid = ir[1]->getValue();
    right = ir[2]->getValue();

    leftBlack = (left > threshold);
    midBlack = (mid > threshold);
    rightBlack = (right > threshold);
}

// --------------------- Alineación ---------------------
bool handleAlignment(Robot *robot, Motor *wheels[4], bool &aligning, int &align_dir,
                     int &alignSteps, bool &attemptOpposite, double &rotSpeed,
                     double left, double mid, double right,
                     bool leftBlack, bool midBlack, bool rightBlack)
{
    const int alignMaxSteps = 40;

    if (!aligning)
        return false;

    double leftVel = (align_dir == -1) ? -rotSpeed : rotSpeed;
    double rightVel = (align_dir == -1) ? rotSpeed : -rotSpeed;
    applyWheelSpeeds(wheels, leftVel, rightVel);
    alignSteps++;

    cout << "ALIGN step=" << alignSteps
         << " L:" << left << " M:" << mid << " R:" << right
         << " || Lb:" << leftBlack << " Mb:" << midBlack << " Rb:" << rightBlack << "\n";

    if (midBlack)
    {
        aligning = false;
        integral = 0;
        last_error = 0;
        alignSteps = 0;
        attemptOpposite = false;
        cout << "-- CENTERED. Exiting align mode --\n";
        applyWheelSpeeds(wheels, 1.0, 1.0);
        return true;
    }

    // Timeout → probar dirección opuesta o recuperación
    if (alignSteps > alignMaxSteps)
    {
        if (!attemptOpposite)
        {
            cout << "-- ALIGN TIMEOUT: trying opposite direction --\n";
            for (int t = 0; t < 6 && robot->step(TIME_STEP) != -1; ++t)
                applyWheelSpeeds(wheels, -1.5, -1.5);
            align_dir = -align_dir;
            attemptOpposite = true;
            alignSteps = 0;
        }
        else
        {
            cout << "-- ALIGN FAILED. Deep recovery maneuver --\n";
            for (int t = 0; t < 10 && robot->step(TIME_STEP) != -1; ++t)
                applyWheelSpeeds(wheels, -2.0, -2.0);
            double lVel = (align_dir == -1) ? rotSpeed : -rotSpeed;
            double rVel = (align_dir == -1) ? -rotSpeed : rotSpeed;
            for (int t = 0; t < 12 && robot->step(TIME_STEP) != -1; ++t)
                applyWheelSpeeds(wheels, lVel, rVel);
            aligning = false;
            attemptOpposite = false;
            alignSteps = 0;
        }
    }

    return true;
}

// --------------------- PID Normal ---------------------
void handlePID(Motor *wheels[4],
               double left, double mid, double right,
               bool leftBlack, bool midBlack, bool rightBlack,
               double &rotSpeed, double distance, double baseSpeed)
{
    double error = 0.0;

    if (midBlack && !leftBlack && !rightBlack)
        error = 0;
    else if (leftBlack && !midBlack && !rightBlack)
        error = -distance * 2.0;
    else if (rightBlack && !midBlack && !leftBlack)
        error = distance * 2.0;
    else if (leftBlack && midBlack && !rightBlack)
        error = -distance * 1.0;
    else if (rightBlack && midBlack && !leftBlack)
        error = distance * 1.0;
    else if (leftBlack && midBlack && rightBlack)
        error = 0;
    else if (rightBlack && midBlack && !leftBlack)
    {
        error = -distance * 2.5;
        rotSpeed = 3.5;
    }
    else if (leftBlack && midBlack && !rightBlack)
    {
        error = distance * 2.5;
        rotSpeed = 3.5;
    }
    else if (!leftBlack && !midBlack && !rightBlack)
    {
        error = (last_error > 0) ? distance : -distance;
        integral = 0;
    }

    double correction = pid(error);
    double baseSpeedDynamic = baseSpeed * (1.0 - min(0.9, fabs(error) / (distance * 3.0)));
    if (fabs(error) > distance * 2.0)
        baseSpeedDynamic *= 0.6;
    baseSpeedDynamic = max(1.2, baseSpeedDynamic);

    double leftSpeed = baseSpeedDynamic - correction;
    double rightSpeed = baseSpeedDynamic + correction;

    applyWheelSpeeds(wheels, leftSpeed, rightSpeed);

    cout << "PID L:" << setw(7) << left
         << " M:" << setw(7) << mid
         << " R:" << setw(7) << right
         << " || Err:" << setw(6) << error
         << " Corr:" << setw(7) << correction
         << " || Lspd:" << setw(6) << leftSpeed
         << " Rspd:" << setw(6) << rightSpeed
         << endl;
}

// --------------------- MAIN ---------------------
int main(int argc, char **argv)
{
    Robot *robot = new Robot();

    Motor *wheels[4];
    DistanceSensor *ir[3];
    initMotors(robot, wheels);
    initSensors(robot, ir);

    const double ir_threshold = 700.0;
    const double distance = 3.0;
    const double baseSpeed = 5.0;
    double rotSpeed = 2.5;

    bool aligning = false;
    int align_dir = 0, alignSteps = 0;
    bool attemptOpposite = false;
    int stuckCounter = 0;
    const int stuckThreshold = 3;

    cout << fixed << setprecision(3);

    while (robot->step(TIME_STEP) != -1)
    {
        double left, mid, right;
        bool leftBlack, midBlack, rightBlack;

        readSensors(ir, left, mid, right, leftBlack, midBlack, rightBlack, ir_threshold);

        // Detección de inicio de alineación
        if (!aligning && ((leftBlack || rightBlack) && !midBlack))
        {
            aligning = true;
            align_dir = leftBlack ? -1 : +1;
            alignSteps = 0;
            attemptOpposite = false;
            integral = 0;
            last_error = 0;
            cout << "-- ENTER ALIGN MODE (" << (align_dir == -1 ? "LEFT" : "RIGHT") << ") --\n";
        }

        // Detectar curvas cerradas
        if (!aligning && ((leftBlack && !midBlack && !rightBlack) || (rightBlack && !midBlack && !leftBlack)))
        {
            if (++stuckCounter > stuckThreshold)
            {
                aligning = true;
                align_dir = leftBlack ? -1 : +1;
                alignSteps = 0;
                attemptOpposite = false;
                integral = 0;
                last_error = 0;
                cout << "-- DEEP TURN RESCUE (" << (align_dir == -1 ? "LEFT" : "RIGHT") << ") --\n";
            }
        }
        else
            stuckCounter = 0;

        if (handleAlignment(robot, wheels, aligning, align_dir, alignSteps, attemptOpposite,
                            rotSpeed, left, mid, right, leftBlack, midBlack, rightBlack))
            continue;

        handlePID(wheels, left, mid, right, leftBlack, midBlack, rightBlack, rotSpeed, distance, baseSpeed);
    }

    delete robot;
    return 0;
}
