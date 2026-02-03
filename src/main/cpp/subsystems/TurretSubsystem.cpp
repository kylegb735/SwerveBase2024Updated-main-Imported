// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/TurretSubsystem.h"
#include "frc/DutyCycleEncoder.h"
#include <Constants.h>
#include "frc/smartdashboard/SmartDashboard.h"

TurretSubsystem::TurretSubsystem(): 
m_turretMotor(20, rev::spark::SparkMax::MotorType::kBrushless),
m_turretEncoder(m_turretMotor.GetAbsoluteEncoder())
{
    degrees = 0;
    wrap = false;
    calibrated = false;
    homing = false;
    aligning = false;
    lastEnc = 0;
    turretAngle = 180;
    rotatespeedCalc = 0;
    zeroOffset = 0;
    resetUp = false;
    resetDown = false;
}

double TurretSubsystem::readEncoder(){
    return m_turretEncoder.GetPosition();
}

double TurretSubsystem::getRelativeDegrees(){
    return m_turretEncoder.GetPosition() * 360 * ((double(36)/ 176));
}

void TurretSubsystem::Periodic(){
    if (calibrated){
        double enc = m_turretEncoder.GetPosition();
        double delta = enc - lastEnc;

        // handle REV wrap-around jump (from 0→1 or 1→0)
        if (delta > 0.5) delta -= 1.0;
        if (delta < -0.5) delta += 1.0;

        turretAngle += (delta) * 360.0 * (36.0 / 176.0) ;

        lastEnc = enc;

        if (!homing){
            if(turretAngle < 15){
                resetUp = true;
            }
            else if(turretAngle > 345){
                resetDown = true;
            }
        }
    }
}

double TurretSubsystem::getDegrees(){
    return turretAngle;
}

void TurretSubsystem::rotate(double joyLeft, double joyRight){
    if (!calibrated){
        m_turretMotor.Set(0.3);
        if (!m_limitSwitch.Get()){
            turretAngle = 30;
            homing = true;
            calibrated = true;
        }
    }
    else if (homing){
        rotatespeedCalc = resetPID.Calculate(turretAngle,180);
        m_turretMotor.SetVoltage(units::volt_t(-rotatespeedCalc));
        if (turretAngle > 178){
            homing = false;
        }
    }
    else if(resetUp){
        rotatespeedCalc = resetPID.Calculate(turretAngle,345);
        m_turretMotor.SetVoltage(units::volt_t(-rotatespeedCalc));
        if ((turretAngle > 90 && m_vision->getTV() == 1 && aligning) || turretAngle > 320){
            resetUp = false;
        }
    }
    else if(resetDown){
        rotatespeedCalc = resetPID.Calculate(turretAngle,15);
        m_turretMotor.SetVoltage(units::volt_t(-rotatespeedCalc));
        if ((turretAngle < 300 && m_vision->getTV() == 1 && aligning) || turretAngle < 40){
            resetDown = false;
        }
    }
    else {
        joyRight = -joyRight;
        m_turretMotor.Set((joyLeft+joyRight));
    }
}

void TurretSubsystem::autoLock(){
    rotatespeedCalc = rotatePID.Calculate(m_vision->getTX(),0);
    m_turretMotor.SetVoltage(units::volt_t(rotatespeedCalc));
}

void TurretSubsystem::reset(){
    calibrated = true;
    homing = false;
    zeroOffset = m_turretEncoder.GetPosition();
    turretAngle = 180;
}