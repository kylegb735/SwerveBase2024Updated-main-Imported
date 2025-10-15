// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "commands/AutoAlign.h"

AutoAlign::AutoAlign(DriveSubsystem* drive, VisionSubsystem* vision): m_drive(drive), m_vision(vision){
  // Use addRequirements() here to declare subsystem dependencies.
  AddRequirements(drive);
  AddRequirements(vision);

}

// Called when the command is initially scheduled.
void AutoAlign::Initialize() {}

// Called repeatedly when this Command is scheduled to run
void AutoAlign::Execute() {
  m_drive->AutoAlign(m_vision->getTX(),0,0);
}

// Called once the command ends or is interrupted.
void AutoAlign::End(bool interrupted) {
}

// Returns true when the command should end.
bool AutoAlign::IsFinished() {
  return fabs(m_vision->getTX()) < 0.05 && fabs(m_vision->getTagX()) < 0.01 && fabs(m_vision->getTagY()) < -1.1;

}
