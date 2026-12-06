package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Rotations;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.ElevatorConstants;
import yams.mechanisms.positional.Elevator;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.local.SparkWrapper;

public class ElevatorSubsystem extends SubsystemBase {
  private final SmartMotorController motor = new SparkWrapper(
      new SparkMax(ElevatorConstants.LEFT_ID, SparkLowLevel.MotorType.kBrushless),
      ElevatorConstants.DCMOTOR,
      ElevatorConstants.MOTOR_CONFIG);
  private final Elevator m_elevator = new Elevator(ElevatorConstants.ELEVATOR_CONFIG, motor);

  public ElevatorSubsystem() {
    new Trigger(() -> m_elevator.getHeight().lte(Meters.of(0.1)))
        .and(() -> motor.getMechanismPositionSetpoint().orElse(Rotations.of(1)).isEquivalent(Rotations.of(0)))
        .whileTrue(m_elevator.set(0));
  }

  public void periodic() {
    m_elevator.updateTelemetry();
  }

  public void simulationPeriodic() {
    m_elevator.simIterate();
  }

  public Command set(double dutycycle) {
    return m_elevator.set(dutycycle);
  }

  public Command setHeight(Distance height) {
    return m_elevator.setHeight(height);
  }
}