#include "Subsystems/Drivetrain/DriveToPose.hpp"

#include <frc/MathUtil.h>
#include <frc/Timer.h>
#include <frc/trajectory/TrapezoidProfile.h>
#include <frc2/command/Command.h>
#include <frc2/command/CommandHelper.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <utility>

#include "Subsystems/Drivetrain/DriveSubsystem.hpp"

namespace SwerveCommand {

  class DriveToPoseCommand final
    : public frc2::CommandHelper<frc2::Command, DriveToPoseCommand> {
 public:
//the constructor initializes every member and adds requirements for drivesubsystem
  DriveToPoseCommand(DriveSubsystem* drive, PoseGoal goal, PoseLimits limits,
                     std::function<void(PoseResult)> onEnd)
      : drive(drive),
        goal(goal),
        limits(limits),
        moving(goal.fieldVelocity != frc::ChassisSpeeds{}),
        onEnd(std::move(onEnd)) {
    SetName("DriveToPose");
    if (drive) AddRequirements(drive);//this gives this command full access over the drive subsystem in a way that won't conflict with any other command
  }
//runs on initialize
  void Initialize() override {
    result.reset();
    settledSince.reset();//this stuff clears anything that could be left over from a previous one
    profile.reset();
//lambda that checks if the inputs are positve
    const auto positive = [](auto value) {
      return value.value() > 0 && std::isfinite(value.value());
    };
    if (!drive || !Valid(goal.pose, goal.fieldVelocity) ||
        (goal.timeout && !positive(*goal.timeout)) || !positive(limits.speed) ||
        !positive(limits.acceleration) || !positive(limits.turn) ||
        !positive(limits.turnAcceleration) || (moving && !IsComposed())) {
      return Fail(PoseResult::InvalidInput);
    }
    if (!ReadSensors()) return;//this checks if readsensors fails, when readsensors does it returns false

    start = pose;//stores pose and velocity at command's start
    initial = goal.entryVelocity.value_or(measured);
    if (!Valid(start, initial)) return Fail(PoseResult::InvalidInput);
    if (!Matches(measured, initial)) return Fail(PoseResult::TrackingError);
    // Ignore encoder noise only when starting without a commanded handoff.
    if (!goal.entryVelocity) {
      if (Speed(initial) < 0.005_mps) initial.vx = initial.vy = 0_mps;
      if (units::math::abs(initial.omega) < 0.5_deg_per_s)
        initial.omega = 0_rad_per_s;
    }

    output = initial;
//this makes the trapezoidprofile. this isn't a functional programming, the function modifies the profile inside itself without returning anything
if (!Plan())return Fail(PoseResult::Infeasible);//if its moving to beginwith/initial velocities and it refuses to plan,
      // it fails because that would break everything worse
timeout = goal.timeout.value_or(CalculateTimeout());

    startTime = lastTime = frc::Timer::GetFPGATimestamp();
  }

//runs every frame like periodic
  void Execute() override {
    if (result) return;
    const auto now = frc::Timer::GetFPGATimestamp();
    const auto dt = now - lastTime;
    const auto elapsed = now - startTime;
    lastTime = now;
    //checks for any sort of time or sensor discrepancies
    if (elapsed >= timeout) return Fail(PoseResult::TimedOut);
    if (dt < 0_s || dt > 100_ms) return Fail(PoseResult::LoopDelay);
    if (!ReadSensors()) return;

    //calculates errors
    const auto distance = pose.Translation().Distance(goal.pose.Translation());
    const auto angle = (goal.pose.Rotation() - pose.Rotation()).Radians();
    const bool near = distance <= kPositionTolerance;
    const bool aligned = units::math::abs(angle) <= kHeadingTolerance;

//
const auto reference = Sample(elapsed);
    const auto dx = reference.pose.X() - pose.X();
    const auto dy = reference.pose.Y() - pose.Y();
    const auto turn = (reference.pose.Rotation() - pose.Rotation()).Radians();
    if (units::math::hypot(dx, dy) > 0.25_m || units::math::abs(turn) > 20_deg)return Fail(PoseResult::TrackingError);

    // Add position feedback to the planned velocity. Fade it out at a pass
    // so the next command inherits the requested velocity.

    //this is a pid of the velocity error with only the p
    double gain = 1.0;
    if (moving)
      gain = std::clamp(((duration - elapsed) / 0.20_s).value(), 0.0, 1.0);
    auto demand = reference.fieldVelocity; //Velocity the controller wants after applying position feedback and speed limits 
      demand.vx += gain * dx / 1_s;
      demand.vy += gain * dy / 1_s;
     demand.omega += gain * 1.5 * turn / 1_s;
    //limits the speeds using the limit function
    demand = Limit(demand, limits.speed, limits.turn);
    //this limits the acceleration
    output = output + Limit(demand - output, limits.acceleration * dt,
                            limits.turnAcceleration * dt);

  //this converts field relative velocities into robot relative. under the hood its some kind of matrix transformation
    const auto robot =
        frc::ChassisSpeeds::FromFieldRelativeSpeeds(output, pose.Rotation());
    if (!Valid(reference.pose, robot)) return Fail(PoseResult::InvalidInput);
    //drives it
    drive->driveRobotRelative(robot);

// Wait for the planned movement to finish before checking completion. Allow half a microsecond for FPGA clock rounding.
    if (elapsed + 0.5_us < duration)
    return;
    if (moving) {
      // Allow up to two nominal ticks for the sensors to catch up. Never report a handoff on the basis of position alone.
      const auto& exit = goal.fieldVelocity;
      if (near && aligned && Matches(measured, exit) &&
          Speed(output - exit) < 1e-7_mps &&
          units::math::abs(output.omega - exit.omega) < 1e-7_rad_per_s)
        result = PoseResult::Reached;
      else if (elapsed >= duration + 40_ms || distance > 0.10_m)
        Fail(PoseResult::TrackingError);
      return;
    }

    // for a stopped goal, it makes sure its been stopped for ksettled which is currently .2s
    if (near && aligned && Matches(measured, {}) && Matches(output, {})) {
      if (!settledSince) settledSince = now;
      if (now - *settledSince >= kSettleTime) result = PoseResult::Reached;
    } else {
      settledSince.reset();
    }
  }

//finishes the command as soon as a result is given,this is part of the frc2::command that automatically runs every frame 
  bool IsFinished() override { return result.has_value(); }

//executes at the end of the command
  void End(bool interrupted) override {
    if (interrupted) result = PoseResult::Interrupted;
    if (drive && (!moving || result != PoseResult::Reached))
      drive->driveRobotRelative({});
    if (onEnd) onEnd(result.value_or(PoseResult::InvalidInput));
  }

 private:
//added 1-2-27 with v5.2
//with this, the trapezoidprofile can only use 75% of acceleration to make room for angular velocity compensation
static constexpr double kTurnPlanFraction = 0.75;
// Gain applied to angular velocity error.
static constexpr double kTurnRateGain = 0.10;
static_assert(kTurnPlanFraction > 0.0 &&kTurnPlanFraction <= 1.0);


  static constexpr auto kPositionTolerance = 0.05_m;
  static constexpr auto kHeadingTolerance = 3_deg;
  static constexpr auto kSettleTime = 0.20_s;

  // sets the result to be whatever the argument is and stops the drivetrain if it can
  //when any result is created the 
  void Fail(PoseResult reason) {result = reason;if (drive) drive->driveRobotRelative({}); }

//reads every sensor. self explanatory
  bool ReadSensors() {
    auto& gyro = Gyro::GetInstance()->ahrs;
    if (!gyro.IsConnected() || gyro.IsCalibrating()) {Fail(PoseResult::GyroUnavailable);return false;}
    pose = drive->GetPose();
    measured = frc::ChassisSpeeds::FromRobotRelativeSpeeds(drive->getRobotRelativeSpeeds(), pose.Rotation());
    if (!Valid(pose, measured)) Fail(PoseResult::InvalidInput);
    return !result;
  }

  //calculates the timeout for each path
  //after duration, 1st number is percentage scale factor of duration (eg .25 is 25%). this allows 25% or x% more time than the
  //calculated ideal path time should take.
  //and the others are the limits that you want your timeout time to fit in
  units::second_t CalculateTimeout() const {
    const auto margin = std::clamp(duration * 0.5, 0.75_s, 2_s);
    return duration + margin + (moving ? 0_s : kSettleTime);
}

  // Choose one ramp time and finish time for X, Y and heading together.
  bool Plan() {
    const auto plannedTurnAccel =limits.turnAcceleration * kTurnPlanFraction;
    const auto dx = goal.pose.X() - start.X();
    const auto dy = goal.pose.Y() - start.Y();
    const auto angle = (goal.pose.Rotation() - start.Rotation()).Radians();
    const auto& exit = goal.fieldVelocity;
    // Require velocities within the limits and no motion away from the goal.
    const auto allowed = [&](const frc::ChassisSpeeds& v) {
  return Speed(v) <= limits.speed && units::math::abs(v.omega) <= limits.turn && (dx * v.vx + dy * v.vy).value() >= -1e-9 &&(angle * v.omega).value() >= -1e-9;};
    if (!allowed(initial) || !allowed(exit)) return false;
    const auto distance = units::math::hypot(dx, dy);
    if (distance < 1e-7_m && (Speed(initial) > 0_mps || Speed(exit) > 0_mps))return false;
    if (units::math::abs(angle) < 1e-7_rad && (initial.omega != 0_rad_per_s || exit.omega != 0_rad_per_s)) return false;
      //timeout calculations section. it can never be more than 30s
    auto budget = 30_s;
    if (goal.timeout) budget = std::min(budget,*goal.timeout - (moving ? 0_s : kSettleTime));

    const auto minimum = std::max(distance / limits.speed, units::math::abs(angle) / limits.turn);
    const auto average = (initial + exit) / 2.0;
    // this section finds the time it will cruise for in the trapezoidprofile
    for (duration = 40_ms; duration < budget; duration += 20_ms) {
      if (duration < minimum) continue;
      for (int part = 10; part >= 1; --part) {
        ramp = duration * (part / 20.0);
        const auto width = duration - ramp;
        cruise = {(dx - average.vx * ramp) / width, (dy - average.vy * ramp) / width, (angle - average.omega * ramp) / width};
        if (!allowed(cruise) ||
            Speed(cruise - initial) > limits.acceleration * ramp ||
            Speed(exit - cruise) > limits.acceleration * ramp ||
            units::math::abs(cruise.omega - initial.omega) > plannedTurnAccel  * ramp ||
            units::math::abs(exit.omega - cruise.omega) >plannedTurnAccel * ramp)
          continue;
        const auto peak = 1.0 / width;
        //trapezoidprofile is kinda like a vector so you can emplace elements to it to create it
        profile.emplace(frc::TrapezoidProfile<units::dimensionless::scalar>::Constraints{peak, peak / ramp});
        return true;
      }
    }
    return false;
  }

  // Evaluate the shared trapezoid at time t. The integrated velocities give
  // the reference position and heading, including nonzero entry and exit
  // speeds.
  PoseGoal Sample(units::second_t t) {
    if (t >= duration) return goal;
    const auto state = profile->Calculate(t, {}, {1.0, {}});
    const auto width = duration - ramp;
    // Scale the profile velocity into a cruise weight between zero and one.
    const double blend = (state.velocity * width).value();
    const auto& exit = goal.fieldVelocity;
    const auto& boundary = t < ramp ? initial : exit;
    const auto velocity = cruise * blend + boundary * (1.0 - blend);

    // Integrating those same weights gives the time spent at each speed.
    const auto cruiseTime = width * state.position.value();
    const auto entryTime = t < ramp ? t - cruiseTime : ramp / 2;
    const auto exitTime = t - cruiseTime - entryTime;
    // Integrate any one axis using the same three time weights.
    const auto travel = [&](auto in, auto mid, auto out) {
      return in * entryTime + mid * cruiseTime + out * exitTime;
    };
    return {{start.X() + travel(initial.vx, cruise.vx, exit.vx),
             start.Y() + travel(initial.vy, cruise.vy, exit.vy),
             start.Rotation() + frc::Rotation2d{travel(initial.omega, cruise.omega, exit.omega)}},
            velocity};
  }

  // Return the length of the field velocity vector, independent of heading.
  static units::meters_per_second_t Speed(const frc::ChassisSpeeds& v) {
    return units::math::hypot(v.vx, v.vy);
  }

  // Reject nonfinite position, heading or velocity before computing outputs.
  static bool Valid(const frc::Pose2d& pose, const frc::ChassisSpeeds& v) {
    return std::isfinite(pose.X().value()) && std::isfinite(pose.Y().value()) &&
           std::isfinite(pose.Rotation().Radians().value()) &&
           std::isfinite(Speed(v).value()) && std::isfinite(v.omega.value());
  }

  // Tighten the tolerance for slow passes so a stopped robot cannot qualify.
  static bool Matches(const frc::ChassisSpeeds& actual,const frc::ChassisSpeeds& target) {
    const auto targetSpeed = Speed(target);
    const auto speedTolerance = targetSpeed == 0_mps
                                    ? 0.05_mps
                                    : std::min(0.10_mps, targetSpeed * 0.25);
    units::radians_per_second_t turnTolerance = 5_deg_per_s;
    if (target.omega != 0_rad_per_s)turnTolerance =std::min(turnTolerance, units::math::abs(target.omega) * 0.25);
    return Speed(actual - target) <= speedTolerance &&units::math::abs(actual.omega - target.omega) <= turnTolerance;
  }

//small helper function that limits the x and y velocities of the argument chassisspeeds by the same scale. used in the execute.
  static frc::ChassisSpeeds Limit(frc::ChassisSpeeds v,units::meters_per_second_t maxSpeed,units::radians_per_second_t maxTurn) {
    const auto speed = Speed(v);
    if (speed > maxSpeed) {
      const double scale = (maxSpeed / speed).value();
      v.vx *= scale;
      v.vy *= scale;
    }
    v.omega = std::clamp(v.omega, -maxTurn, maxTurn);
    return v;
  }

//member variables
  DriveSubsystem* drive;
  PoseGoal goal;
  PoseLimits limits;
  bool moving;
  std::function<void(PoseResult)> onEnd;

  std::optional<PoseResult> result;
  frc::Pose2d start, pose;
  frc::ChassisSpeeds initial, cruise, measured, output; //output is Velocity the controller requests after applying acceleration limits
  //measured is Velocity calculated from the actual swerve module measurements
  //curise is velocity during the cruise period of a trapezoid movement
  units::second_t startTime{}, lastTime{}, duration{}, ramp{}, timeout{};
  std::optional<units::second_t> settledSince;
  std::optional<frc::TrapezoidProfile<units::dimensionless::scalar>> profile;
};

//this commandptr, when invoked, creates a new drivetoposecommand and points to it for all its life
frc2::CommandPtr DriveToPose(DriveSubsystem* drive, PoseGoal goal,PoseLimits limits,std::function<void(PoseResult)> onEnd) {
  return frc2::CommandPtr{std::make_unique<DriveToPoseCommand>(drive, goal, limits, std::move(onEnd))};
}

}  