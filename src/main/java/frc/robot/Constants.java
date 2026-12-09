package frc.robot;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Mass;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.math.ExponentialProfilePIDController;
import yams.mechanisms.config.ElevatorConfig;
import yams.mechanisms.config.FlyWheelConfig;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;

public final class Constants {
  public static final class DrivebaseConstants {
    public static final Mass ROBOT_MASS = Kilograms.of(100); //TODO: use real mass
    public static final double LOOP_TIME = 0.13; // s, 20ms + 110ms sprk max velocity lag

    public static final LinearVelocity MAX_SPEED = MetersPerSecond.of(2.0); // m/s TODO: use real max speed
    public static final double WHEEL_LOCK_TIME = 10; // Hold time on motor brakes when disabled in seconds
  }

  public static class IntakeConstants {
    public static final int MOTOR_ID = 30;
    public static final double INTAKE_DUTY_CYCLE = .5;
    public static final double OUTTAKE_DUTY_CYCLE = -.8;
    public static final double OUTTAKE_ROTATIONS = 3.0; // TODO: tune outtake distance
    public static final Current CURRENT_LIMIT = Amps.of(40);

    public static final SmartMotorControllerConfig SMC_CONFIG = new SmartMotorControllerConfig()
        .withControlMode(ControlMode.CLOSED_LOOP)
        .withTelemetry("IntakeMotor", TelemetryVerbosity.HIGH)
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(18.0/34.0)))
        .withMotorInverted(false)
        .withIdleMode(MotorMode.COAST)
        .withStatorCurrentLimit(CURRENT_LIMIT);

    public static final FlyWheelConfig FLYWHEEL_CONFIG = new FlyWheelConfig()
        .withDiameter(Inches.of(2))
        .withTelemetry("Intake", TelemetryVerbosity.LOW);
  }

  public static class ElevatorConstants {
    public static final int LEFT_ID = 40;
    public static final int RIGHT_ID = 41;

    public static final Distance BOTTOM_HEIGHT = Inches.of(0);
    public static final Distance PANTRY_HEIGHT = Inches.of(10);
    public static final Distance FIRST_LEVEL_HEIGHT = Inches.of(43.75);
    public static final Distance SECOND_LEVEL_HEIGHT = Inches.of(57.75);
    public static final Distance THIRD_LEVEL_HEIGHT = Inches.of(72.25);

    // config stuff
    public static final Mass ELEVATOR_MASS = Kilograms.of(20); // TODO: use real elevator mass
    public static final Distance CIRCUMFERENCE = Inches.of(0.25/* chain pitch */).times(16/* tooth count */); // TODO: use real elevator sprocket tooth count
    public static final Distance HEIGHT = Inches.of(72.5);
    public static final DCMotor DCMOTOR = DCMotor.getNEO(1);
    public static final MechanismGearing GEARING = new MechanismGearing(GearBox.fromReductionStages(5, 5, 1.0/2.0)); // two 5:1s, then cascade rigging counts as 1/2

    public static final SmartMotorControllerConfig SMC_CONFIG = new SmartMotorControllerConfig()
        .withMechanismCircumference(CIRCUMFERENCE)
        .withClosedLoopController(30, 0, 0)
        .withExponentialProfile(ExponentialProfilePIDController
            .createElevatorConstraints(Volts.of(12),
                DCMOTOR,
                ELEVATOR_MASS,
                CIRCUMFERENCE.div(2 * Math.PI),
                GEARING))
        .withSoftLimits(Meters.of(0), HEIGHT.minus(Inches.of(.25))) // .25" below max height
        .withStartingPosition(Meters.of(0)) // Required to simulate the elevator
        .withGearing(GEARING)
        .withIdleMode(MotorMode.BRAKE)
        .withTelemetry("ElevatorMotor", TelemetryVerbosity.HIGH)
        .withStatorCurrentLimit(Amps.of(40))
        .withVoltageCompensation(Volts.of(12))
        .withMotorInverted(false)
        .withFeedforward(new ElevatorFeedforward(0, 0.1, 0, 0))
        .withControlMode(ControlMode.CLOSED_LOOP);

    public static final ElevatorConfig ELEVATOR_CONFIG = new ElevatorConfig()
        .withHardLimits(Meters.of(0), Meters.of(1.8415))
        .withCarriageWeight(ELEVATOR_MASS) // Required to simulate the elevator
        .withTelemetry("Elevator", TelemetryVerbosity.HIGH);
  }
}
