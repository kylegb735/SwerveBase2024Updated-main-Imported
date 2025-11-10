// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "commands/moveServo.h"

moveServo::moveServo(ArmSubsystem* arm, double angle): m_arm(arm), m_angle(angle) {
  // Use addRequirements() here to declare subsystem dependencies.
  AddRequirements(m_arm);
}

// Called when the command is initially scheduled.
void moveServo::Initialize() {}

// Called repeatedly when this Command is scheduled to run
void moveServo::Execute() {
  m_arm->TurnToAngleButton(m_angle);
}

// Called once the command ends or is interrupted.
void moveServo::End(bool interrupted) {}

// Returns true when the command should end.
bool moveServo::IsFinished() {
  return false;
}
