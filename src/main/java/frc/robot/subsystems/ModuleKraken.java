// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.robot.subsystems.DriveConstants.Translation;
import frc.robot.subsystems.DriveConstants.Turn;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.telemetry.Telemetry;

@Logged
public class ModuleKraken {
  private final TalonFX driveMotor;
  private final TalonFX turnMotor;

  // This is both an absolute and relative encoder
  // private final CANcoder driveEncoder;
  private final CANcoder turnEncoder;
  // PID?
  private final PIDController drivePIDController;
  private final PIDController turnPIDController; // log

  private final SimpleMotorFeedforward driveFF;
  private final SimpleMotorFeedforward turnFF;

  private final MagnetSensorConfigs directionConfig;

  private final double chassisAngularOffset;

  private SwerveModuleVelocity desiredState;
  double angleSetpoint;

  private double voltage;

  /** Creates a swerve module and configures its motors and encoder. */
  public ModuleKraken(
      int driveID,
      int turnID,
      int canCoderID,
      double magnetOffset,
      double chassisAngularOffset,
      boolean turnInverted) {
    this.chassisAngularOffset = chassisAngularOffset;

    driveMotor = new TalonFX(driveID, Translation.CAN_BUS);
    configureDriveTalon(driveMotor, Translation.CURRENT_LIMIT);

    turnMotor = new TalonFX(turnID, Translation.CAN_BUS);
    configureTurnTalon(turnMotor, canCoderID, Turn.CURRENT_LIMIT, turnInverted);

    drivePIDController = new PIDController(Translation.PID.P, Translation.PID.I, Translation.PID.D);
    turnPIDController = new PIDController(Turn.PID.P, Turn.PID.I, Turn.PID.D);
    turnPIDController.enableContinuousInput(-Math.PI, Math.PI);

    driveFF = new SimpleMotorFeedforward(Translation.FF.S, Translation.FF.V);
    turnFF = new SimpleMotorFeedforward(Turn.FF.S, Turn.FF.V);
    // DEVICE IDS SHOULD BE CHANGED!!
    driveMotor.setPosition(0);

    directionConfig = new MagnetSensorConfigs();
    turnEncoder = new CANcoder(canCoderID, Translation.CAN_BUS);
    directionConfig.withAbsoluteSensorDiscontinuityPoint(0.5);
    directionConfig.MagnetOffset = magnetOffset;
    turnEncoder
        .getConfigurator()
        .apply(directionConfig.withSensorDirection(SensorDirectionValue.CounterClockwise_Positive));

    double absolutePosition =
        turnEncoder.getAbsolutePosition().waitForUpdate(0.1).getValueAsDouble();
    turnMotor.setPosition(absolutePosition);
  }

  /** Returns the measured drive velocity and wheel angle. */
  public SwerveModuleVelocity getState() {
    return new SwerveModuleVelocity(
        getDriveVelocity(), new Rotation2d(getTurnAngle() - chassisAngularOffset));
  }

  /** Drives the module to a state, with PID and feedforward on the drive motor. */
  public void setDesiredState(SwerveModuleVelocity state) {
    SwerveModuleVelocity optimized = state.optimize(getState().angle);
    driveMotor.setVoltage(
        driveFF.calculate(optimized.velocity)
            + drivePIDController.calculate(getDriveVelocity(), optimized.velocity));

    if (Math.abs(turnPIDController.getError()) < .2) {
      turnMotor.setVoltage(0);
    } else {
      turnMotor.setVoltage(
          turnPIDController.calculate(getState().angle.getRadians(), optimized.angle.getRadians()));
    }
    desiredState = optimized;
  }

  /** Drives the module to a state, with only feedforward on the drive motor. */
  public void setDesiredStateNoPID(SwerveModuleVelocity state) {
    SwerveModuleVelocity optimized = state.optimize(getState().angle);
    angleSetpoint = optimized.angle.getRadians();
    driveMotor.setVoltage(driveFF.calculate(optimized.velocity));
    // going right breaks the frontleft motor but you can fix it bro!!! but I can't fix any of the
    // other ones
    voltage = turnPIDController.calculate(getState().angle.getRadians(), angleSetpoint);
    turnMotor.setVoltage(voltage);
    Telemetry.log("Swerve " + driveMotor.getDeviceID() + ":", optimized.toString());
    desiredState = optimized;
  }

  /** Returns the last turn voltage set by setDesiredStateNoPID. */
  public double getVoltage() {
    return voltage;
  }

  /** Returns the absolute encoder reading, in rotations. */
  public double getAbsolute() {
    return turnEncoder.getAbsolutePosition().getValueAsDouble();
  }

  /**
   * This configures a TalonFX motor's neutral mode to brake and sets the current limit
   *
   * @param
   */
  public static void configureDriveTalon(TalonFX motor, int currentLimit) {
    TalonFXConfiguration config = new TalonFXConfiguration();
    // config.Feedback.SensorToMechanismRatio = 1 / Translation.POS_CONVERSION_FACTOR;
    config.CurrentLimits.SupplyCurrentLimit = currentLimit;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

    motor.getConfigurator().apply(config);
  }

  /**
   * Configures turning TalonFX motor (sensor ratio, current limit, brake)
   *
   * @param motor
   * @param encoderID
   * @param currentLimit
   * @param inverted
   */
  public static void configureTurnTalon(
      TalonFX motor, int encoderID, int currentLimit, boolean inverted) {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.Feedback.FeedbackRemoteSensorID = encoderID;
    config.Feedback.SensorToMechanismRatio =
        1.0; // / Translation.POS_CONVERSION_FACTOR; // cancoder seems to be
    // attached outside of gearbox
    config.CurrentLimits.SupplyCurrentLimit = currentLimit;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    // config.MotorOutput.Inverted = inverted ? InvertedValue.CounterClockwise_Positive : IN;

    // motor.setNeutralMode(NeutralModeValue.Brake);
    // motor.getConfigurator().apply(new
    // CurrentLimitsConfigs().withSupplyCurrentLimit(currentLimit));
    // motor.getConfigurator().apply(new
    // FeedbackConfigs().withSensorToMechanismRatio(Translation.POS_CONVERSION_FACTOR));

    if (inverted) {
      config.MotorOutput.withInverted(InvertedValue.CounterClockwise_Positive);
    } else {
      config.MotorOutput.withInverted(InvertedValue.Clockwise_Positive);
    }

    motor.getConfigurator().apply(config);
  }

  /** Sets the drive motor voltage. */
  public void setDriveVoltage(double volts) {
    driveMotor.setVoltage(volts);
  }

  /** Sets the turn motor voltage. */
  public void setTurnVoltage(double volts) {
    turnMotor.setVoltage(volts);
  }

  /** Returns the drive distance and wheel angle. */
  public SwerveModulePosition getSwerveModulePosition() {
    return new SwerveModulePosition(getDrivePosition(), getState().angle);
  }

  /** Returns the last requested state. */
  public SwerveModuleVelocity getDesiredState() {
    return desiredState;
  }

  /** Returns the turn encoder velocity, scaled by the turn velocity conversion factor. */
  public double getTurnVelocity() {
    return turnEncoder.getVelocity().getValueAsDouble() * Turn.VEL_CONVERSION_FACTOR;
  }

  /** Returns the drive velocity, in meters per second. */
  public double getDriveVelocity() {
    return driveMotor.getVelocity().getValueAsDouble() * Translation.VEL_CONVERSION_FACTOR;
  }

  /** Returns the drive distance, in meters. */
  public double getDrivePosition() {
    return driveMotor.getPosition().getValueAsDouble() * Translation.POS_CONVERSION_FACTOR;
  }

  /** Returns the absolute turn angle, in radians. */
  public double getTurnAngle() {
    return turnEncoder.getAbsolutePosition().getValueAsDouble() / Turn.POS_CONVERSION_FACTOR;
  }

  /** Resets the drive motor position to zero. */
  public void resetEncoders() {
    driveMotor.setPosition(0);
  }

  /** Returns an equivalent state that turns the wheel less. */
  public static SwerveModuleVelocity optimizeTest(
      SwerveModuleVelocity desiredState, Rotation2d currentAngle) {
    Rotation2d delta = desiredState.angle.minus(currentAngle);
    if (Math.abs(delta.getRadians()) == Math.PI) {
      return new SwerveModuleVelocity(-desiredState.velocity, currentAngle);
    } else if (Math.abs(delta.getRadians()) > 3 * Math.PI / 2) {
      return new SwerveModuleVelocity(
          desiredState.velocity,
          desiredState.angle.rotateBy(Rotation2d.fromRadians(-(2 * Math.PI - delta.getRadians()))));
    } else if (Math.abs(delta.getRadians()) > Math.PI / 2) {
      return new SwerveModuleVelocity(
          -desiredState.velocity,
          desiredState.angle.rotateBy(Rotation2d.fromRadians(-(Math.PI - delta.getRadians()))));
    } else {
      return new SwerveModuleVelocity(desiredState.velocity, desiredState.angle);
    }
  }
}
