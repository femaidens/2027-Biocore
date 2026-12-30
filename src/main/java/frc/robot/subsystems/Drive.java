// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static org.wpilib.units.Units.Radians;

import com.ctre.phoenix6.hardware.Pigeon2;
import frc.robot.Ports.DrivetrainPorts;
import frc.robot.subsystems.DriveConstants.Drivetrain;
import frc.robot.subsystems.DriveConstants.Translation;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.Angle;

@Logged
public class Drive extends SubsystemBase {

  private final PIDController rotPidController;
  private final PIDController xPidController;
  private final PIDController yPidController;

  private final SwerveDrivePoseEstimator swerveEstimator;

  private final ModuleKraken frontLeft;
  private final ModuleKraken frontRight;
  private final ModuleKraken rearLeft;
  private final ModuleKraken rearRight;

  private DoubleSupplier xSpeedRatio;
  private DoubleSupplier ySpeedRatio;
  private DoubleSupplier rotSpeedRatio;

  private final List<ModuleKraken> modules;

  private final Pigeon2 gyro;

  public final SwerveDriveOdometry odometry;

  private ChassisVelocities speeds = new ChassisVelocities();

  /** Creates a new Drive. */
  public Drive() {

    rotPidController =
        new PIDController(
            DriveConstants.Translation.RotPID.P,
            DriveConstants.Translation.RotPID.I,
            DriveConstants.Translation.RotPID.D);
    xPidController =
        new PIDController(
            DriveConstants.Translation.XPID.P,
            DriveConstants.Translation.XPID.I,
            DriveConstants.Translation.XPID.D);
    yPidController =
        new PIDController(
            DriveConstants.Translation.YPID.P,
            DriveConstants.Translation.YPID.I,
            DriveConstants.Translation.YPID.D);

    rotPidController.enableContinuousInput(-Math.PI, Math.PI);
    xPidController.enableContinuousInput(-180, 180);
    yPidController.enableContinuousInput(-180, 180);

    rotPidController.setTolerance(3);
    xPidController.setTolerance(0.05);
    yPidController.setTolerance(0.05);

    frontLeft =
        new ModuleKraken(
            DrivetrainPorts.FRONT_LEFT_DRIVE,
            DrivetrainPorts.FRONT_LEFT_TURN,
            DrivetrainPorts.FRONT_LEFT_CANCODER,
            Translation.FRONT_LEFT_MAG_OFFSET,
            Translation.FRONT_LEFT_ANGOFFSET,
            false);
    frontRight =
        new ModuleKraken(
            DrivetrainPorts.FRONT_RIGHT_DRIVE,
            DrivetrainPorts.FRONT_RIGHT_TURN,
            DrivetrainPorts.FRONT_RIGHT_CANCODER,
            Translation.FRONT_RIGHT_MAG_OFFSET,
            Translation.FRONT_RIGHT_ANGOFFSET,
            false);
    rearLeft =
        new ModuleKraken(
            DrivetrainPorts.REAR_LEFT_DRIVE,
            DrivetrainPorts.REAR_LEFT_TURN,
            DrivetrainPorts.REAR_LEFT_CANCODER,
            Translation.REAR_LEFT_MAG_OFFSET,
            Translation.REAR_LEFT_ANGOFFSET,
            false);
    rearRight =
        new ModuleKraken(
            DrivetrainPorts.REAR_RIGHT_DRIVE,
            DrivetrainPorts.REAR_RIGHT_TURN,
            DrivetrainPorts.REAR_RIGHT_CANCODER,
            Translation.REAR_RIGHT_MAG_OFFSET,
            Translation.REAR_RIGHT_ANGOFFSET,
            false);

    modules = List.of(frontLeft, frontRight, rearLeft, rearRight);

    // totally not sure, would need to check

    gyro = new Pigeon2(DrivetrainPorts.GYRO_ID, Translation.CAN_BUS);
    odometry =
        new SwerveDriveOdometry(
            Drivetrain.DRIVE_KINEMATICS,
            gyro.getRotation2d(),
            new SwerveModulePosition[] {
              frontLeft.getSwerveModulePosition(),
              frontRight.getSwerveModulePosition(),
              rearLeft.getSwerveModulePosition(),
              rearRight.getSwerveModulePosition()
            });
    zeroHeading();

    swerveEstimator =
        new SwerveDrivePoseEstimator(
            DriveConstants.Drivetrain.DRIVE_KINEMATICS,
            gyro.getRotation2d(),
            getSwerveModulePosition(),
            new Pose2d(),
            DriveConstants.Drivetrain.STATE_STD_DEV,
            DriveConstants.Drivetrain.VISION_STD_DEV);
  }

  /** Creates a Drive from existing modules, gyro and PID controllers. */
  public Drive(
      ModuleKraken fl,
      ModuleKraken fr,
      ModuleKraken rl,
      ModuleKraken rr,
      Pigeon2 gyro,
      PIDController rotPid,
      PIDController xPid,
      PIDController yPid) {
    this.frontLeft = fl;
    this.frontRight = fr;
    this.rearLeft = rl;
    this.rearRight = rr;
    this.modules = List.of(frontLeft, frontRight, rearLeft, rearRight);
    this.gyro = gyro;
    this.rotPidController = rotPid;
    this.xPidController = xPid;
    this.yPidController = yPid;

    // Configure PIDs
    rotPidController.enableContinuousInput(-Math.PI, Math.PI);
    rotPidController.setTolerance(2);

    this.odometry =
        new SwerveDriveOdometry(
            Drivetrain.DRIVE_KINEMATICS, gyro.getRotation2d(), getSwerveModulePosition());

    this.swerveEstimator =
        new SwerveDrivePoseEstimator(
            DriveConstants.Drivetrain.DRIVE_KINEMATICS,
            gyro.getRotation2d(),
            getSwerveModulePosition(),
            new Pose2d(),
            DriveConstants.Drivetrain.STATE_STD_DEV,
            DriveConstants.Drivetrain.VISION_STD_DEV);
  }

  /** Returns the robot pose from the pose estimator. */
  public Pose2d getPose2d() {
    return swerveEstimator.getEstimatedPosition();
  }

  /** Returns the estimated pose of the shooter, which is offset from the center of the robot. */
  public Pose2d getShooterPose2d() {
    Transform2d shooterOffset = new Transform2d(-0.254, 0.2240026, new Rotation2d());

    return swerveEstimator.getEstimatedPosition().plus(shooterOffset);
  }

  /** Drives to a field position (meters) and heading. This command does not end by itself. */
  public Command driveToPoseCommand(double x, double y, Angle r) {
    return this.run(() -> driveToPose(x, y, r));
  }

  /** Runs one step of driving to a field position (meters) and heading. */
  public void driveToPose(double x, double y, Angle r) {
    Pose2d currentPose = this.getPose2d();
    double xVel = xPidController.calculate(currentPose.getX(), x);
    double yVel = yPidController.calculate(currentPose.getY(), y);

    double rotVel =
        rotPidController.calculate(
            currentPose.getRotation().getRadians(), r.in(Radians) // double check where climb is
            );
    xVel = Math.clamp(xVel, -2.0, 2.0);
    yVel = Math.clamp(yVel, -2.0, 2.0);
    rotVel = Math.clamp(rotVel, -Math.PI, Math.PI);

    this.driveRaw(xVel, yVel, rotVel);
  }

  /** Drives at field-relative velocities, in meters per second and radians per second. */
  public void driveRaw(double xVel, double yVel, double rotVel) {
    speeds = new ChassisVelocities(xVel, yVel, rotVel).toRobotRelative(gyro.getRotation2d());
    SwerveModuleVelocity[] moduleStates =
        Drivetrain.DRIVE_KINEMATICS.toSwerveModuleVelocities(speeds);
    setModuleStates(moduleStates);
  }

  // consider changing to profiledpid control
  /**
   * drivin
   *
   * @param xSpeedRatio x direction (front and back)
   * @param ySpeedRatio y direction (right is positive, left is negative)
   * @param rotSpeedRatio
   * @return
   */
  public void driveRatio(
      DoubleSupplier xSpeedRatio, DoubleSupplier ySpeedRatio, DoubleSupplier rotSpeedRatio) {
    this.xSpeedRatio = xSpeedRatio;
    this.ySpeedRatio = ySpeedRatio;
    this.rotSpeedRatio = rotSpeedRatio;
    double xVel = xSpeedRatio.getAsDouble() * Drivetrain.MAX_SPEED * Drivetrain.SPEED_FACTOR;
    double yVel = ySpeedRatio.getAsDouble() * Drivetrain.MAX_SPEED * Drivetrain.SPEED_FACTOR;
    double rotVel =
        rotSpeedRatio.getAsDouble() * Drivetrain.MAX_ROT_SPEED * Drivetrain.SPEED_FACTOR;

    speeds = new ChassisVelocities(xVel, yVel, rotVel).toRobotRelative(gyro.getRotation2d());
    SwerveModuleVelocity[] moduleStates =
        Drivetrain.DRIVE_KINEMATICS.toSwerveModuleVelocities(speeds);
    setModuleStates(moduleStates);
  }

  /** sets the swerve ModuleStates */
  public void setModuleStates(SwerveModuleVelocity[] desiredStates) {
    SwerveModuleVelocity[] limitedStates =
        SwerveDriveKinematics.desaturateWheelVelocities(desiredStates, Drivetrain.MAX_SPEED);
    frontLeft.setDesiredStateNoPID(limitedStates[0]);
    frontRight.setDesiredStateNoPID(limitedStates[1]);
    rearLeft.setDesiredStateNoPID(limitedStates[2]);
    rearRight.setDesiredStateNoPID(limitedStates[3]);
  }

  /** Drives at robot-relative velocities. */
  public void setChassisVelocities(ChassisVelocities speedd) {
    SwerveModuleVelocity[] moduleStates =
        Drivetrain.DRIVE_KINEMATICS.toSwerveModuleVelocities(speedd);
    setModuleStates(moduleStates);
  }

  /** Returns the last velocities requested by driveRaw or driveRatio. */
  public ChassisVelocities getDesiredChassisVelocities() {
    return speeds;
  }

  /** Returns the measured robot-relative velocities. */
  public ChassisVelocities getCurrentChassisVelocities() {
    return DriveConstants.Drivetrain.DRIVE_KINEMATICS.toChassisVelocities(
        getSwerveModuleStates()[0],
        getSwerveModuleStates()[1],
        getSwerveModuleStates()[2],
        getSwerveModuleStates()[3]);
  }

  /** Returns module positions, ordered front left, front right, rear left, rear right. */
  public SwerveModulePosition[] getSwerveModulePosition() {
    return new SwerveModulePosition[] {
      frontLeft.getSwerveModulePosition(),
      frontRight.getSwerveModulePosition(),
      rearLeft.getSwerveModulePosition(),
      rearRight.getSwerveModulePosition()
    };
  }

  /** x formation with wheels to prevent movement */
  public Command setXCmd() {
    return this.run(() -> {
      frontLeft.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromRadians(Math.PI / 4)));
      frontRight.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromRadians(Math.PI / 4)));
      rearLeft.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromRadians(Math.PI / 4)));
      rearRight.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromRadians(Math.PI / 4)));
    });
  }

  /** Sets wheels straight for sysid */
  public Command setStraightCmd() {
    return this.run(() -> {
      frontLeft.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(0)));
      frontRight.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(0)));
      rearLeft.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(0)));
      // only rear right is acting up, consider changing it to 180 degrees
      rearRight.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(0)));
    });
  }

  /** Drives forward slowly with all wheels straight. */
  public Command driveStraightCmd() {
    return this.run(() -> {
      frontLeft.setDesiredState(new SwerveModuleVelocity(.2, Rotation2d.fromRadians(0)));
      frontRight.setDesiredState(new SwerveModuleVelocity(.2, Rotation2d.fromRadians(0)));
      rearLeft.setDesiredState(new SwerveModuleVelocity(.2, Rotation2d.fromRadians(0)));
      rearRight.setDesiredState(new SwerveModuleVelocity(.2, Rotation2d.fromRadians(0)));
    });
  }

  /**
   * @return currently-estimated pose of robot
   */
  public Pose2d getPose() {
    return odometry.getPose();
  }

  /** Returns the measured state of each module. */
  public SwerveModuleVelocity[] getSwerveModuleStates() {
    return modules.stream().map(m -> m.getState()).toArray(SwerveModuleVelocity[]::new);
  }

  /** Returns the last requested state of each module. */
  public SwerveModuleVelocity[] getDesiredSwerveModuleStates() {
    return modules.stream().map(m -> m.getDesiredState()).toArray(SwerveModuleVelocity[]::new);
  }

  /** Returns the last turn voltage of each module. */
  public double[] getVoltage() {
    return new double[] {
      frontLeft.getVoltage(), frontRight.getVoltage(), rearLeft.getVoltage(), rearRight.getVoltage()
    };
  }

  /** Returns the absolute encoder reading of each module, in rotations. */
  public double[] getAbsolutes() {
    return new double[] {
      frontLeft.getAbsolute(),
      frontRight.getAbsolute(),
      rearLeft.getAbsolute(),
      rearRight.getAbsolute()
    };
  }

  /** resets the odometry to the specified pose */
  public void resetOdometry(Pose2d pose) {
    odometry.resetPosition(
        gyro.getRotation2d(),
        new SwerveModulePosition[] {
          frontLeft.getSwerveModulePosition(),
          frontRight.getSwerveModulePosition(),
          rearLeft.getSwerveModulePosition(),
          rearRight.getSwerveModulePosition()
        },
        pose);
  }

  /**
   * Gets the angle of the gyro in radians (ideally)
   *
   * @return in radians
   */
  public double getAngle() {
    return gyro.getYaw().getValueAsDouble();
  }

  /** Zero the gyro heading */
  public void zeroHeading() {
    gyro.reset();
  }

  /** Zeroes the gyro heading. */
  public Command resetGyro() {
    return this.runOnce(() -> zeroHeading());
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    // if gyro is inverted, getRotation2d() --- getAngle() can be negated
    swerveEstimator.update(gyro.getRotation2d(), getSwerveModulePosition());
    Telemetry.log("Gyro Angle", getAngle());
    Telemetry.log("angle", getAngle());
  }
}
