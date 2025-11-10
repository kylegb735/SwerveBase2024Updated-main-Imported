#include "subsystems/VisionSubsystem.h"
#include "networktables/NetworkTable.h"
#include "networktables/NetworkTableInstance.h"
#include "networktables/NetworkTableEntry.h"
#include "networktables/NetworkTableValue.h"
#include <frc/smartdashboard/SmartDashboard.h>
#include "vector"
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Rotation2d.h>
#include <frc/estimator/SwerveDrivePoseEstimator.h> 
#include <array>
#include <frc/Timer.h>
#include <networktables/NetworkTableInstance.h>
#include <frc/DriverStation.h>
#include "subsystems/DriveSubsystem.h"

VisionSubsystem::VisionSubsystem() {}
void VisionSubsystem::Periodic(){
    frc::SmartDashboard::PutNumber("TX", VisionSubsystem::getTX());
}
void VisionSubsystem::putShuffleboard() {
    //frc::SmartDashboard::PutNumber("TX", VisionSubsystem::getTX());
}

double VisionSubsystem::getTX() {
    return nt::NetworkTableInstance::GetDefault().GetTable("limelight")->GetEntry("tx").GetDouble(0.0);
}

double VisionSubsystem::getTY() {
    return nt::NetworkTableInstance::GetDefault().GetTable("limelight")->GetEntry("ty").GetDouble(0.0);
}

int VisionSubsystem::getID() {
    return nt::NetworkTableInstance::GetDefault().GetTable("limelight")->GetEntry("tid").GetInteger(0);
}

std::vector<double> VisionSubsystem::getPose() {
    return nt::NetworkTableInstance::GetDefault().GetTable("limelight")->GetEntry("botpose").GetDoubleArray(std::span<double>{});
}

std::vector<double> VisionSubsystem::getRelativePose() {
    return nt::NetworkTableInstance::GetDefault().GetTable("limelight")->GetEntry("botpose_targetspace").GetDoubleArray(std::span<double>{});
}
double VisionSubsystem::getTagX(){
    auto pose = getRelativePose();
    return pose[0];
}
double VisionSubsystem::getTagY(){
    auto pose = getRelativePose();
    return pose[2];
}
 
void VisionSubsystem::AddLimelightVision(){
  auto inst = nt::NetworkTableInstance::GetDefault();
  auto table = inst.GetTable("limelight");

  if (!table) return;

  // Alliance-aware key: blue/red versions match WPILib field coordinates.
  bool isRed = frc::DriverStation::GetAlliance().value_or(frc::DriverStation::Alliance::kBlue)
               == frc::DriverStation::Alliance::kRed;

  std::string key = isRed ? "botpose_wpired" : "botpose_wpiblue";
  std::vector<double> botpose = nt::NetworkTableInstance::GetDefault().GetEntry(key).GetDoubleArray(std::vector<double>(6, 0.0));

  // If no detection, bail out.
  double tv = table->GetNumber("tv", 0.0);
  if (tv < 0.5 || botpose.size() < 6) return;

  // Convert Limelight pose -> WPILib Pose2d
  double x = botpose[0];  // meters
  double y = botpose[1];  // meters
  double yawDegrees = botpose[5];  // degrees
  frc::Pose2d visionPose{
      units::meter_t{x},
      units::meter_t{y},
      frc::Rotation2d(units::degree_t{yawDegrees})
  };

  // Get latency (ms) from Limelight network table keys (tl or botpose_latency)
  double latencyMs = table->GetNumber("tl", 0.0);
  latencyMs += table->GetNumber("cl", 0.0); // capture + pipeline latency
  double latencySec = latencyMs / 1000.0;
  double timestamp = frc::Timer::GetFPGATimestamp().value() - latencySec;

  // Optional: reject wild jumps (>3m difference)
  double dist = m_drive->m_odometry.GetEstimatedPosition().Translation().Distance(visionPose.Translation()).value();
  if (dist > 3.0) return;  // skip this update if it's obviously wrong

  // Adjust vision trust dynamically (simple heuristic)
  std::array<double, 3> measurementStdDevs = m_drive->visionStdDevs; // base trust
  double ta = table->GetNumber("ta", 0.0); // target area (larger = closer)
  if (ta > 0.0) {
    double factor = std::clamp(1.0 - ta / 30.0, 0.3, 1.0); // closer target = more trust
    for (double& s : measurementStdDevs) s *= factor;
  }

  // Apply the vision correction (Kalman update)
  m_drive->m_odometry.AddVisionMeasurement(visionPose,units::time::second_t(timestamp),measurementStdDevs);
  // Debug outputs
  frc::SmartDashboard::PutNumber("VisionX", x);
  frc::SmartDashboard::PutNumber("VisionY", y);
  frc::SmartDashboard::PutNumber("VisionYaw", yawDegrees);
  frc::SmartDashboard::PutNumber("VisionLatency", latencySec);
}



// frc::Pose2d VisionSubsystem::getBotPose2d() {
//     auto pose = getPose();
//     if (pose.size() < 6) return frc::Pose2d(); 

//     units::meter_t x{pose[0]};
//     units::meter_t y{pose[1]};
//     frc::Rotation2d rot{units::degree_t{pose[5]}};

//     return frc::Pose2d{x, y, rot};
// }


// double VisionSubsystem::getID(){
//     auto fiducials = getfiducials();
//     return fiducials[0];
// }

double VisionSubsystem::getDistance(double targetHeight){
    double ty = VisionSubsystem::getTY();
    double mountAngle = 0;
    double goalHeight = targetHeight;
    double cameraHeight = 19.375;

    double angleSum = ty+mountAngle;

    double angleRadians = angleSum * (3.14159 / 180.0);


    return (goalHeight - cameraHeight)/tan(angleRadians);

}