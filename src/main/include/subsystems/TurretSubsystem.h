// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc2/command/SubsystemBase.h>
#include <frc2/command/SubsystemBase.h>
#include <rev/SparkMax.h>
#include <frc/DutyCycleEncoder.h>
#include <subsystems/VisionSubsystem.h>
#include <frc/controller/PIDController.h>
#include <frc/DigitalInput.h>

class TurretSubsystem : public frc2::SubsystemBase {
 public:
  TurretSubsystem();
  rev::spark::SparkMax m_turretMotor;
  rev::spark::SparkAbsoluteEncoder m_turretEncoder;
  frc::DigitalInput m_limitSwitch{1};
  VisionSubsystem* m_vision;
  /**
   * Will be called periodically whenever the CommandScheduler runs.
   */
  void Periodic() override;
  double readEncoder();
  double getRelativeDegrees();
  double getDegrees();
  void rotate(double joyLeft, double joyRight);
  void autoLock();
  void reset();
  
  frc::PIDController resetPID{
    0.471,0,0.1
  };
  frc::PIDController rotatePID{
    0.671,0,0.0
  };

  int resets;
  double degrees;
  double lastEnc;
  double turretAngle;
  bool wrap;
  bool calibrated;
  bool homing;
  bool aligning;
  double zeroOffset;
  bool resetUp;
  bool resetDown;
  double rotatespeedCalc;
 private:
  // Components (e.g. motor controllers and sensors) should generally be
  // declared private and exposed only through public methods.
};
