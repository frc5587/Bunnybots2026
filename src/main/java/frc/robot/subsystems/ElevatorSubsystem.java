package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.Pair;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;
import yams.mechanisms.positional.Elevator;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.local.SparkWrapper;

public class ElevatorSubsystem extends SubsystemBase {
  private SparkMax leftSpark = new SparkMax(ElevatorConstants.LEFT_ID, SparkLowLevel.MotorType.kBrushless);
  private SparkMax rightSpark = new SparkMax(ElevatorConstants.RIGHT_ID, SparkLowLevel.MotorType.kBrushless);

  private SmartMotorControllerConfig leftConfig = ElevatorConstants.SMC_CONFIG.clone().withSubsystem(this);
  private SmartMotorControllerConfig rightConfig = ElevatorConstants.SMC_CONFIG.clone().withSubsystem(this);

  private SmartMotorController leftSMC = new SparkWrapper(leftSpark, ElevatorConstants.DCMOTOR, leftConfig.withMotorInverted(false));
  private SmartMotorController rightSMC = new SparkWrapper(rightSpark, ElevatorConstants.DCMOTOR, rightConfig.withLooselyCoupledFollowers(leftSMC));

  private final Elevator m_elevator = new Elevator(ElevatorConstants.ELEVATOR_CONFIG, rightSMC);

  public ElevatorSubsystem() {
    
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

  public Command bottom() {
    return m_elevator.setHeight(ElevatorConstants.BOTTOM_HEIGHT);
  }
  public Command pantry() {
    return m_elevator.setHeight(ElevatorConstants.PANTRY_HEIGHT);
  }
  public Command firstLevel() {
    return m_elevator.setHeight(ElevatorConstants.FIRST_LEVEL_HEIGHT);
  }
  public Command secondLevel() {
    return m_elevator.setHeight(ElevatorConstants.SECOND_LEVEL_HEIGHT);
  }
  public Command thirdLevel() {
    return m_elevator.setHeight(ElevatorConstants.THIRD_LEVEL_HEIGHT);
  }
}