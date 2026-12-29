// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;

import com.ctre.phoenix6.CANBus;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;

/** Add your docs here. */
public final class DriveConstants {
  // **************MODULE CONSTANTS******************//
  public static final class Translation {
    public static final double GEAR_RATIO = 6.75;
    public static final double DRIVE_MOTOR_FREE_SPEED = UnitConversions.feetToMeters(15);
    public static final double WHEEL_DIAMETER = UnitConversions.inchesToMeters(4);
    public static final double WHEEL_RADIUS = UnitConversions.inchesToMeters(2);
    public static final double WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * Math.PI;

    // modules stuff
    public static final int CURRENT_LIMIT = 40;
    public static final double POS_CONVERSION_FACTOR =
        WHEEL_DIAMETER * Math.PI / GEAR_RATIO; // meters;
    public static final double VEL_CONVERSION_FACTOR =
        WHEEL_DIAMETER * Math.PI / GEAR_RATIO; // meters per second

    public static final double FRONT_LEFT_ANGOFFSET = Math.PI; // -Math.PI / 2;
    public static final double FRONT_RIGHT_ANGOFFSET = 0;
    public static final double REAR_LEFT_ANGOFFSET = Math.PI; // Math.PI;
    public static final double REAR_RIGHT_ANGOFFSET = 0; // Math.PI / 2;

    public static final double FRONT_LEFT_MAG_OFFSET = -0.0891;
    public static final double FRONT_RIGHT_MAG_OFFSET = -0.3696;
    public static final double REAR_LEFT_MAG_OFFSET = 0.2878;
    public static final double REAR_RIGHT_MAG_OFFSET = 0.3979;

    // CHANGE THIS FOR TALONS! (Update: Fixed For Now...)
    public static final CANBus CAN_BUS = new CANBus();

    public static final LinearVelocity MAX_TRANSLATION_VELOCITY = MetersPerSecond.of(1);
    public static final LinearAcceleration MAX_TRANSLATION_ACCELERATION =
        MetersPerSecondPerSecond.of(1.0);

    public static final class PID {
      public static final double P = 0.001;
      public static final double I = 0;
      public static final double D = 0.00005;

      private PID() {}
    }

    public static final class RotPID {
      public static final double P = .0005;
      public static final double I = 0;
      public static final double D = 0.0005;

      private RotPID() {}
    }

    public static final class XPID {
      public static final double P = 1;
      public static final double I = 0;
      public static final double D = 0.00005;

      private XPID() {}
    }

    public static final class YPID {
      public static final double P = 1;
      public static final double I = 0;
      public static final double D = 0.00005;

      private YPID() {}
    }

    public static final class AutoPID {
      public static final double P = .001;
      public static final double I = 0;
      public static final double D = .00005;

      private AutoPID() {}
    }

    public static final class FF {
      public static final double S = 0.064397;
      public static final double V = 2.5716;
      public static final double A = 0.15861;

      private FF() {}
    }

    private Translation() {}
  }

  public static final class DriveSimConstants {
    public static final double DRIVE_FORWARD_VOLTAGE = 5;
    public static final double TURNING_PID_POSITION_TOL = 5;
    public static final double TURNING_PID_VELOCITY_TOL = 5;
    public static final double DRIVE_PID_POSITION_TOL = 5;
    public static final double DRIVE_PID_VELOCITY_TOL = 5;

    private DriveSimConstants() {}
  }

  public static final class Turn {
    public static final Angle RADIAN_POSE_RED = Degrees.of(2265);
    public static final Angle RADIAN_POSE_BLUE = Degrees.of(2266);

    public static final int CURRENT_LIMIT = 35;
    public static final double POS_CONVERSION_FACTOR = 1.0 / (Math.PI * 2); // (2*Math.PI)/(150/7);
    public static final double VEL_CONVERSION_FACTOR = 2 * Math.PI / (150 / 7);
    public static final int AVERAGE_DEPTH = 0;
    public static final AngularVelocity MAX_ANGULAR_VELOCITY = RadiansPerSecond.of(1);
    public static final AngularAcceleration MAX_ANGULAR_ACCELERATION =
        RadiansPerSecondPerSecond.of(2.0);

    public static final class PID {
      public static final double P = 2.5;
      public static final double I = 0;
      public static final double D = 0;

      private PID() {}
    }

    public static final class FF {
      public static final double S = 0;
      public static final double V = 0;
      public static final double A = 0;

      // public static final double G = 0;

      private FF() {}
    }

    private Turn() {}
  }

  // **************DRIVETRAIN CONSTANTS******************//
  public static final class Drivetrain {
    public static final double TRACK_WIDTH =
        UnitConversions.inchesToMeters(21.75); // distance between right and left
    public static final double WHEEL_BASE =
        UnitConversions.inchesToMeters(21.75); // distance between front and back
    // VERIFY THIS IS IN THE CORRECT ORDER
    public static final SwerveDriveKinematics DRIVE_KINEMATICS =
        new SwerveDriveKinematics(
            new Translation2d(WHEEL_BASE / 2, TRACK_WIDTH / 2), // fl
            new Translation2d(WHEEL_BASE / 2, -TRACK_WIDTH / 2), // fr
            new Translation2d(-WHEEL_BASE / 2, TRACK_WIDTH / 2), // rl
            new Translation2d(-WHEEL_BASE / 2, -TRACK_WIDTH / 2) // rr
            );
    public static final double MAX_SPEED = 7.5; // in meters
    public static final double MAX_ROT_SPEED = Math.PI * 2; // in rad/s
    public static final double SPEED_FACTOR = 1.0;
    public static final double WHEEL_COF = 1; // not true

    public static final Matrix<N3, N1> STATE_STD_DEV = VecBuilder.fill(0.5, 0.5, 0.5);
    public static final Matrix<N3, N1> VISION_STD_DEV = VecBuilder.fill(1, 1, 1);

    private Drivetrain() {}
  }

  public static final class NeoMotorConstants {
    public static final double FREE_SPEED_RPM = 5676;

    private NeoMotorConstants() {}
  }

  private DriveConstants() {}
}
