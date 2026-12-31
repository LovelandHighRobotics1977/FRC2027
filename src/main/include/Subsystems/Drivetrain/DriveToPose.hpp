#pragma once

#include <frc/geometry/Pose2d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc2/command/CommandPtr.h>
#include <units/acceleration.h>
#include <units/angular_acceleration.h>
#include <units/time.h>

#include <functional>
#include <optional>

class DriveSubsystem;

//I put drivetopose things in our already existing swervecommand namespace
namespace SwerveCommand {

struct PoseGoal {
  frc::Pose2d pose;
  frc::ChassisSpeeds fieldVelocity{};
  units::second_t timeout{5_s};
  // On consecutive legs pass the previous goal's fieldVelocity here. Otherwise use the measured start velocity, avoids a one-cycle sensor lag
  std::optional<frc::ChassisSpeeds> entryVelocity{};
};

// Limits for the whole translation vector and for turning respectively
struct PoseLimits {
  units::meters_per_second_t speed{0.30_mps};
  units::meters_per_second_squared_t acceleration{0.50_mps_sq};
  units::radians_per_second_t turn{30_deg_per_s};
  units::radians_per_second_squared_t turnAcceleration{60_deg_per_s_sq};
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
 * Create one DriveToPose V4 command for a WPILib command group or a stop.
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
