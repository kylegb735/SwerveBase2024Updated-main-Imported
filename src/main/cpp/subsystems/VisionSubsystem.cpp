#include "subsystems/VisionSubsystem.h"
#include "networktables/NetworkTable.h"
#include "networktables/NetworkTableInstance.h"
#include "networktables/NetworkTableEntry.h"
#include "networktables/NetworkTableValue.h"
#include <frc/smartdashboard/SmartDashboard.h>
#include "vector"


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

// std::vector<double> VisionSubsystem::getfiducials() {
//     // return nt::NetworkTableInstance::GetDefault().GetTable("limelight")->GetEntry("rawfiducials").GetDoubleArray(std::span<double>{});
// }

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