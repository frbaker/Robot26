// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc/XboxController.h>
#include <frc/controller/PIDController.h>
#include <frc/controller/ProfiledPIDController.h>
#include <frc/smartdashboard/SendableChooser.h>
#include <frc2/command/Command.h>
#include <frc2/command/InstantCommand.h>
#include <frc2/command/PIDCommand.h>
#include <frc2/command/ParallelRaceGroup.h>
#include <frc2/command/RunCommand.h>
#include <frc/DigitalInput.h>

#include "Constants.h"
#include "subsystems/DriveSubsystem.h"
#include "subsystems/Camera.h"
#include "subsystems/Shooter.h"
#include "subsystems/Climber.h"
#include "subsystems/Intake.h"
#include "subsystems/LEDs.h"

/**
 * This class is where the bulk of the robot should be declared.  Since
 * Command-based is a "declarative" paradigm, very little robot logic should
 * actually be handled in the {@link Robot} periodic methods (other than the
 * scheduler calls).  Instead, the structure of the robot (including subsystems,
 * commands, and button mappings) should be declared here.
 */
class RobotContainer {
 public:
  RobotContainer();

  frc2::CommandPtr GetAutonomousCommand();
  frc2::CommandPtr GetShootClimbAuto();
  frc2::CommandPtr GetShootClimbRightAuto();
  frc2::CommandPtr GetOverBumpAuto();
  frc2::CommandPtr GetOverBumpAutoLeftSide();
  frc2::CommandPtr GetStraightBackAuto();
  void ConfigureAlliance();
  void StopAll();

 private:
  // The driver's controller
  frc::XboxController m_driverController{OIConstants::kDriverControllerPort};
  frc::XboxController m_coDriverController{OIConstants::kCoDriverControllerPort};

  // The robot's subsystems and commands are defined here...

  // The robot's subsystems
  DriveSubsystem m_drive;
  CameraSubsystem m_camera;
  ShooterSubsystem m_shooter;
  ClimberSubsystem m_climber;
  IntakeSubsystem m_intake;
  LEDsSubsystem m_leds;

  // The chooser for the autonomous routines
  frc::SendableChooser<std::string> m_chooser;

  bool fieldRelative = true;
  bool m_isRedAlliance = false;

  int priorityTag = 0;

  frc::DigitalInput m_ClimberLimitSwitch{AutonomousRoutine::kLimitSwitchChannel};

  // Auto routine state
  double m_autoStartHeading = 0.0;
  double m_autoTargetHeading = 0.0;
  double m_autoPhase5StartX = 0.0;
  double m_autoPhase5StartY = 0.0;
  double m_autoPhase8StartX = 0.0;
  double m_autoPhase8StartY = 0.0;

  // Teleop 180 spin state
  double m_teleSpinTarget = 0.0;
  bool m_teleSpinActive = false;

  // Reads the shooter RPM offset from SmartDashboard (slider adjustment)
  double GetShooterRPMOffset();

  void ConfigureButtonBindings();
};
