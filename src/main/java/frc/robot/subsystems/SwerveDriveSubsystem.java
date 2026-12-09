package frc.robot.subsystems;

import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.reduxrobotics.sensors.canandgyro.Canandgyro;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DrivebaseConstants;

import java.io.File;
import java.io.IOException;
import java.util.function.DoubleSupplier;
import limelight.networktables.AngularVelocity3d;
import org.json.simple.parser.ParseException;

import swervelib.SwerveDrive;
import swervelib.SwerveInputStream;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

public class SwerveDriveSubsystem extends SubsystemBase {

  /**
   * Constraints used when pathfinding to a point with PathPlanner, matching the
   * defaults configured in the PathPlanner GUI settings.
   */
  private static final PathConstraints PATHFINDING_CONSTRAINTS = new PathConstraints(
      MetersPerSecond.of(3.0), MetersPerSecondPerSecond.of(3.0),
      DegreesPerSecond.of(540), DegreesPerSecondPerSecond.of(720));

  private final SwerveDrive drive;

  /** Raw Canandgyro, only set when the YAGSL IMU is actually a Canandgyro. */
  private Canandgyro gyro;

  public SwerveDriveSubsystem() {
    SmartDashboard.putData(this);

    // YAGSL telemetry is a static config instead of a per-drive config object.
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;

    try {
      drive = new SwerveParser(new File(Filesystem.getDeployDirectory(), "swerve/base"))
          .createSwerveDrive(DrivebaseConstants.MAX_SPEED.in(MetersPerSecond),
              new Pose2d(3, 3, Rotation2d.kZero));
    } catch (IOException e) {
      throw new RuntimeException("Failed to load YAGSL swerve configuration", e);
    }
    
    configurePathPlanner();
  }

  /**
   * Configure {@link AutoBuilder} to {@link SwerveDrive} so that {@link Command}s
   * built from PathPlanner paths and autos can drive this subsystem.
   */
  private void configurePathPlanner() {
    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings();
    } catch (IOException | ParseException e) {
      throw new RuntimeException("Failed to load PathPlanner GUI settings", e);
    }

    AutoBuilder.configure(
        drive::getPose,
        drive::resetOdometry,
        drive::getRobotVelocity,
        (speeds, feedforwards) -> drive.drive(
            speeds,
            drive.kinematics.toSwerveModuleStates(speeds),
            feedforwards.linearForces()),
        new PPHolonomicDriveController(new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0)),
        config,
        () -> DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red,
        this);
  }

  /**
   * Drive to the given point on the field using PathPlanner's on-the-fly
   * pathfinding.
   *
   * @param point {@link Pose2d} to drive to. Field relative, blue-origin where
   *              0deg is facing towards RED alliance.
   * @return {@link Command} that pathfinds to the given point.
   */
  public Command driveToPointPathPlanner(Pose2d point) {
    return AutoBuilder.pathfindToPose(point, PATHFINDING_CONSTRAINTS);
  }

  /**
   * Zero the gyro, resetting the robot's heading to face away from the driver
   * station (0deg, red alliance side).
   *
   * @return {@link Command} that zeroes the gyro.
   */
  public Command zeroGyro() {
    return Commands.runOnce(drive::zeroGyro, this).withName("Zero Gyro");
  }

  /**
   * Build a {@link SwerveInputStream} (field relative) from joystick suppliers,
   * with the rotation axis controlling angular velocity.
   */
  public SwerveInputStream getAngularVelocityStream(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rot) {
    return SwerveInputStream.of(drive, x, y).withControllerRotationAxis(rot);
  }

  /**
   * Get the current heading of the robot, as reported by odometry.
   *
   * @return {@link Rotation2d} of the robot's heading.
   */
  public Rotation2d getHeading() {
    return drive.getOdometryHeading();
  }

  /**
   * Get the gyro's full 3 axis orientation (roll, pitch, and yaw) as a
   * {@link Rotation3d}. YAGSL handles the simulated gyro itself.
   *
   * @return {@link Rotation3d} of the gyro.
   */
  public Rotation3d getGyroRotation3d() {
    return drive.getGyroRotation3d();
  }

  /**
   * Get the robot's full 3 axis angular velocity (roll, pitch, and yaw rates),
   * read directly off the raw {@link Canandgyro}. Only the yaw rate is required
   * for MegaTag2.
   *
   * @return {@link AngularVelocity3d} of the gyro's roll, pitch, and yaw rates.
   */
  public AngularVelocity3d getGyroAngularVelocity() {
    if (RobotBase.isSimulation() || gyro == null) {
      return new AngularVelocity3d(RotationsPerSecond.zero(), RotationsPerSecond.zero(), RotationsPerSecond.zero());
    }
    return new AngularVelocity3d(RotationsPerSecond.of(gyro.getAngularVelocityRoll()),
        RotationsPerSecond.of(gyro.getAngularVelocityPitch()),
        RotationsPerSecond.of(gyro.getAngularVelocityYaw()));
  }

  /**
   * Gets the measured pose (position and rotation) of the robot, as reported by
   * odometry.
   *
   * @return The robot's pose.
   */
  public Pose2d getPose() {
    return drive.getPose();
  }

  /**
   * Reset the pose estimator to the given pose.
   *
   * @param pose Pose to reset to. Field relative, blue-origin.
   */
  public void resetOdometry(Pose2d pose) {
    drive.resetOdometry(pose);
  }

  /**
   * Get the {@link Field2d} used to display the robot's pose, so callers (e.g.
   * vision subsystems) can publish additional
   * {@link edu.wpi.first.wpilibj.smartdashboard.FieldObject2d}s onto the same
   * field widget instead of creating their own.
   *
   * @return {@link Field2d} of the drive.
   */
  public Field2d getField2d() {
    return drive.field;
  }

  /**
   * Fuse a vision-derived pose measurement, e.g. from
   * {@link frc.robot.subsystems.vision.LimelightVisionSubsystem}, into the
   * drive's pose estimator.
   *
   * @param visionPose       Vision-measured {@link Pose2d}, field relative,
   *                         blue-origin.
   * @param timestampSeconds Timestamp the measurement was taken at, matching
   *                         {@link edu.wpi.first.wpilibj.Timer#getFPGATimestamp()}.
   */
  public void addVisionMeasurement(Pose2d visionPose, double timestampSeconds) {
    drive.addVisionMeasurement(visionPose, timestampSeconds);
  }

  /** Drive field-relative using the given input stream. */
  public Command drive(SwerveInputStream stream) {
    return run(() -> drive.driveFieldOriented(stream.get()));
  }

  @Override
  public void periodic() {
    // YAGSL updates odometry and telemetry on its own
    // (see SwerveDriveTelemetry.verbosity in the constructor).
  }

  /** Ground-truth simulated pose (maple-sim), or the measured pose on a real robot. */
  public Pose2d getSimPose() {
    return drive.getMapleSimDrive()
        .map(sim -> sim.getSimulatedDriveTrainPose())
        .orElseGet(drive::getPose);
  }

  public SwerveDrivePoseEstimator createPoseEstimator() {
    return new SwerveDrivePoseEstimator(drive.kinematics, drive.getYaw(), drive.getModulePositions(),
        drive.getPose());
  }

  public void updatePoseEstimator(SwerveDrivePoseEstimator visionPoseEstimator) {
    visionPoseEstimator.update(drive.getYaw(), drive.getModulePositions());
  }
}