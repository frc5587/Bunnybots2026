package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Rotation;
import static edu.wpi.first.units.Units.Rotations;

import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.IntakeConstants;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.local.SparkWrapper;

public class IntakeSubsystem extends SubsystemBase {
  private SmartMotorControllerConfig smcConfig = IntakeConstants.SMC_CONFIG.withSubsystem(this);
  private SparkMax spark = new SparkMax(IntakeConstants.MOTOR_ID, MotorType.kBrushless);
  private SmartMotorController smc = new SparkWrapper(spark, DCMotor.getNEO(1), smcConfig);
  private FlyWheel intake = new FlyWheel(IntakeConstants.FLYWHEEL_CONFIG, smc);

  public IntakeSubsystem() {
    SmartDashboard.putBoolean("Intake Stalling", false);
    SmartDashboard.putNumber("Intake Dutycycle", 0.0);
  }

  /**
   * Sets intake dutycycle to 0, slows down slowly
   * @return A command to stop the intake.
   */
  public Command stop() {
    return intake.set(0);
  }

  /**
   * Starts spinning the intake at a specific dutycycle
   * @return A command to start the intake.
   */
  public Command intake() {
    return intake.set(IntakeConstants.INTAKE_DUTY_CYCLE);
  }

  /**
   * Starts spinning the intake at the dutycycle stored in smartdashboard as "Intake Dutycycle"
   * @return A command to manually spin the intake
   */
  public Command manual() {
    return intake.set(() -> SmartDashboard.getNumber("Intake Dutycycle", 0.0));
  }

  /**
   * Starts spinning the intake at a specific dutycycle
   * @return A command to start the intake.
   */
  public Command outtakeContinuous() {
    return intake.set(IntakeConstants.OUTTAKE_DUTY_CYCLE);
  }

  /**
   * Starts spinning the intake at a specific dutycycle
   * @return A command to start the intake.
   */
  public Command outtakeOnce() {
    return Commands.runOnce(() -> smc.setEncoderPosition(Angle.ofBaseUnits(0, Rotations)))
           .andThen(intake.set(IntakeConstants.OUTTAKE_DUTY_CYCLE).raceWith(Commands.waitUntil(() -> Math.abs(smc.getRotorPosition().in(Rotation)) > IntakeConstants.OUTTAKE_ROTATIONS)))
           .andThen(intake.set(IntakeConstants.INTAKE_DUTY_CYCLE).raceWith(Commands.waitUntil(() -> Math.abs(smc.getRotorPosition().in(Rotation)) < 1.0)));
  }

  /**
   * If the current draw is >90% of the current limit it will trigger
   * @return A trigger for when the intake is stallingg
   */
  public Trigger isStalling() {
    return new Trigger(() -> spark.getOutputCurrent() >= 0.90*IntakeConstants.CURRENT_LIMIT.in(Amps));
  }

  @Override
  public void periodic() {
    intake.updateTelemetry();

    SmartDashboard.putNumber("intake position????", smc.getRotorPosition().in(Rotation));

    SmartDashboard.putNumber("intake velocity", smc.getMechanismVelocity().in(RPM));
    if (smc.getMechanismSetpointVelocity().isPresent()) {
      SmartDashboard.putNumber("intake setpoint", smc.getMechanismSetpointVelocity().get().in(RPM));
    }
    SmartDashboard.putBoolean("Intake Stalling", isStalling().getAsBoolean());
  }

  @Override
  public void simulationPeriodic() {
    intake.simIterate();
  }
}