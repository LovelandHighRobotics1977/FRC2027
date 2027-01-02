#ifndef _DRIVE_TO_POSE_H
#define _DRIVE_TO_POSE_H
#include <frc/geometry/Pose2d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc2/command/CommandPtr.h>
#include <units/acceleration.h>
#include <units/angular_acceleration.h>
#include <units/time.h>

#include <functional>
#include <optional>

//forward declaration is more efficient than including it
class DriveSubsystem;

//I put drivetopose things in our already existing swervecommand namespace
namespace SwerveCommand {

struct PoseGoal {
  frc::Pose2d pose;
  frc::ChassisSpeeds fieldVelocity{};
  std::optional<units::second_t> timeout{};
  std::optional<frc::ChassisSpeeds> entryVelocity{};
};

struct PoseLimits {
  units::meters_per_second_t speed{10_mps};
  units::meters_per_second_squared_t acceleration{2_mps_sq};
  units::radians_per_second_t turn{180_deg_per_s};
  units::radians_per_second_squared_t turnAcceleration{360_deg_per_s_sq};
};

enum class PoseResult {
  Reached,
  TimedOut,
  Interrupted,
  InvalidInput,
  GyroUnavailable,
  LoopDelay,
  Infeasible,
  TrackingError
};
//ai generated summary cause I was lazy
/**
 * Create one DriveToPose V5.2 command for a WPILib command group or a stop.
 * The drive must outlive the command. The command reads its start pose when
 * scheduled and reports the result once through the optional onEnd callback.
 *
 * For a moving goal, immediately follow this leg with a command that requires
 * the same drivetrain. Pass this leg's fieldVelocity as the next leg's
 * entryVelocity. Use OnlyIf to run that leg only after PoseResult::Reached.
 * End a route with a zero velocity goal. Never insert a wait after a moving
 * goal. WPILib can tell if a command is composed, but cannot verify what
 * will run next.
 */
frc2::CommandPtr DriveToPose(DriveSubsystem* drive, PoseGoal goal,
                             PoseLimits limits = {},
                             std::function<void(PoseResult)> onEnd = {});

}  // namespace SwerveCommand
#endif