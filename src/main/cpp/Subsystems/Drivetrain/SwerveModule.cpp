// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/Drivetrain/SwerveModule.hpp"
#include "headers/Headers.hpp"

SwerveModule::SwerveModule(const int driveMotorID,     const int angleMotorID,       const int angleEncoderID, units::turn_t magnetOffset)
					  : m_driveMotor{driveMotorID}, m_angleMotor{angleMotorID}, m_angleEncoder{angleEncoderID} {

	driveMotorPID.kS = Drivetrain::Module::Motor::Drive::PID::S;
	driveMotorPID.kV = Drivetrain::Module::Motor::Drive::PID::V;
	driveMotorPID.kA = Drivetrain::Module::Motor::Drive::PID::A;
	driveMotorPID.kP = Drivetrain::Module::Motor::Drive::PID::P;
	driveMotorPID.kI = Drivetrain::Module::Motor::Drive::PID::I;
	driveMotorPID.kD = Drivetrain::Module::Motor::Drive::PID::D;
	driveMotorConfig.WithSlot0(driveMotorPID);
	driveMotorConfig.MotorOutput.Inverted = true;
	driveMotorConfig.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;
	driveMotorConfig.Feedback.WithFeedbackSensorSource(ctre::phoenix6::signals::FeedbackSensorSourceValue::RotorSensor);
	m_driveMotor.GetConfigurator().Apply(driveMotorConfig);

	angleMotorPID.kS = Drivetrain::Module::Motor::Angle::PID::S;
	angleMotorPID.kV = Drivetrain::Module::Motor::Angle::PID::V;
	angleMotorPID.kA = Drivetrain::Module::Motor::Angle::PID::A;
	angleMotorPID.kP = Drivetrain::Module::Motor::Angle::PID::P;
	angleMotorPID.kI = Drivetrain::Module::Motor::Angle::PID::I;
	angleMotorPID.kD = Drivetrain::Module::Motor::Angle::PID::D;
	angleMotorConfig.WithSlot0(angleMotorPID);
	angleMotorConfig.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;
	angleMotorConfig.Feedback.WithRemoteCANcoder(m_angleEncoder);
	angleMotorConfig.Feedback.SensorToMechanismRatio = 1;
	angleMotorConfig.MotorOutput.Inverted = false;
	angleMotorConfig.ClosedLoopGeneral.ContinuousWrap = true;
	m_angleMotor.GetConfigurator().Apply(angleMotorConfig);

	angleEncoderConfig.MagnetOffset = 1_tr-magnetOffset; //was 1-magnetOffset.value();, removing .value() and adding _tr to the one fixed a compile error
	angleEncoderConfig.AbsoluteSensorDiscontinuityPoint = 1_tr;
	angleEncoderConfig.SensorDirection = ctre::phoenix6::signals::SensorDirectionValue::Clockwise_Positive;
	m_angleEncoder.GetConfigurator().Apply(angleEncoderConfig);
}

// Use -1 only when physical counterclockwise steering DECREASES the
// configured CANcoder reading on all modules. +1 restores the original sign.
// The same conversion works in both directions. Leave the Talon loop intact.
static constexpr double kSteeringSign = -1.0;

frc::SwerveModuleState SwerveModule::GetState() {
    // WPILib expects a counterclockwise-positive wheel angle.
    const auto angle = kSteeringSign * m_angleEncoder.GetAbsolutePosition().GetValue();
    return {
        (m_driveMotor.GetVelocity().GetValue().value() * Drivetrain::Module::Motor::Drive::distance_per_rotation) / 1_s,
        units::degree_t{angle}
    };
}

frc::SwerveModulePosition SwerveModule::GetPosition() {
    // The pose estimator must use the same steering convention as GetState().
    const auto angle = kSteeringSign * m_angleEncoder.GetAbsolutePosition().GetValue();
    return {
        m_driveMotor.GetPosition().GetValue().value() * Drivetrain::Module::Motor::Drive::distance_per_rotation,
        units::degree_t{angle}
    };
}

void SwerveModule::SetDesiredState(const frc::SwerveModuleState& referenceState) {
    // Optimize using measured and requested angles in WPILib coordinates.
    const auto angle = kSteeringSign * m_angleEncoder.GetAbsolutePosition().GetValue();
    state = referenceState;
    state.Optimize(frc::Rotation2d{units::degree_t{angle}});

    // Convert the optimized target back to the Talon's existing sensor convention.
    const auto target = kSteeringSign * units::turn_t{state.angle.Degrees()};
    m_angleMotor.SetControl(ctre::phoenix6::controls::PositionDutyCycle{target});
    m_driveMotor.Set((state.speed / Drivetrain::Movement::Maximum::Linear::Velocity).value());
}
