// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.DrivebaseConstants;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.SwerveDriveSubsystem;
import swervelib.SwerveInputStream;

public class RobotContainer {
  private final PowerDistribution pdh = new PowerDistribution();
  private final CommandXboxController driver = new CommandXboxController(0);
  private final CommandXboxController operator = new CommandXboxController(1);
  private final SendableChooser<Command> autoChooser;

  private final ElevatorSubsystem elevator = new ElevatorSubsystem();
  private final IntakeSubsystem intake = new IntakeSubsystem();
  private final SwerveDriveSubsystem swerve = new SwerveDriveSubsystem();
  // private final PhotonVisionSubsystem photonVision = new PhotonVisionSubsystem(swerve);

  SlewRateLimiter slewRateLimiter1 = new SlewRateLimiter(DrivebaseConstants.DRIVE_RAMP_RATE);
  SlewRateLimiter slewRateLimiter2 = new SlewRateLimiter(DrivebaseConstants.DRIVE_RAMP_RATE);
  SlewRateLimiter slewRateLimiter3 = new SlewRateLimiter(DrivebaseConstants.DRIVE_RAMP_RATE);

  private final SwerveInputStream driveStream = swerve.getAngularVelocityStream(() -> slewRateLimiter1.calculate(driver.getLeftY()),
                                                                                () -> slewRateLimiter2.calculate(driver.getLeftX()),
                                                                                driver::getRightX)
                                                .withControllerHeadingAxis(driver::getRightX, driver::getRightY)
                                                .headingWhile(false)
                                                .deadband(0.05)
                                                .allianceRelativeControl(true);

  private final SwerveInputStream aimingDriveStream = swerve.getAngularVelocityStream(() -> slewRateLimiter3.calculate(driver.getLeftY() / 2.0),
                                                                                () -> Math.max(-0.1, Math.min(0.1, driver.getLeftX())),
                                                                                driver::getRightX)
                                                .withControllerHeadingAxis(() -> -1, () -> 0)
                                                .headingWhile(true)
                                                .deadband(0.05)
                                                .allianceRelativeControl(true);

  public RobotContainer() {
    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", autoChooser);
    pdh.clearStickyFaults();

    configureBindings();
  }

  private void configureBindings() {
    swerve.setDefaultCommand(swerve.drive(driveStream));
    intake.setDefaultCommand(intake.stop());

    driver.x().whileTrue(swerve.drive(aimingDriveStream))
              .onFalse(swerve.drive(driveStream));
    driver.start().onTrue(swerve.zeroGyro());

    operator.y().onTrue(elevator.thirdLevel());
    operator.b().onTrue(elevator.secondLevel());
    operator.a().onTrue(elevator.firstLevel());
    operator.x().onTrue(intake.outtakeOnce());

    operator.leftTrigger().onTrue(elevator.bottom());
    operator.leftBumper().onTrue(elevator.pantry());

    operator.povRight().whileTrue(intake.manual());
    operator.povDown().whileTrue(elevator.homeToBottom());

    operator.rightTrigger().whileTrue(intake.intake());
    operator.rightBumper().whileTrue(intake.outtakeContinuous());
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}