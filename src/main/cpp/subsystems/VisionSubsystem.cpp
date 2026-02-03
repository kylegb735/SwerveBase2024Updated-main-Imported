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

int VisionSubsystem::getTV() {
    return nt::NetworkTableInstance::GetDefault().GetTable("limelight")->GetEntry("tv").GetInteger(0);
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