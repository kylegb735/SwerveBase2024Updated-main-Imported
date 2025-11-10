// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/ArmSubsystem.h"

ArmSubsystem::ArmSubsystem() = default;

void ArmSubsystem::TurnToAngle(double angle){
    KGBServo.SetPosition((angle+1)/2);
}

void ArmSubsystem::TurnToAngleButton(double angle){
    KGBServo.SetAngle(angle);
}

// This method will be called once per scheduler run
void ArmSubsystem::Periodic() {}
