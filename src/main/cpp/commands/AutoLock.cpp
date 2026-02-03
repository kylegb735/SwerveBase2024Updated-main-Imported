// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "commands/AutoLock.h"

AutoLock::AutoLock(TurretSubsystem* turret, VisionSubsystem* vision): m_turret(turret), m_vision(vision) {
  // Use addRequirements() here to declare subsystem dependencies.
  AddRequirements(turret);
  AddRequirements(vision);
}

// Called when the command is initially scheduled.
void AutoLock::Initialize() {
  m_turret->aligning = true;
}

// Called repeatedly when this Command is scheduled to run
void AutoLock::Execute() {
  if (!m_turret->resetDown && !m_turret->resetUp){
    m_turret->autoLock();
  }
  else {
    m_turret->rotate(0, 0);
  }
}

// Called once the command ends or is interrupted.
void AutoLock::End(bool interrupted) {
  m_turret->aligning = false;
}

// Returns true when the command should end.
bool AutoLock::IsFinished() {
  return false;
}