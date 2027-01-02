// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.CANBus;
import org.wpilib.epilogue.Logged;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
@Logged
public final class Constants {
  public static final class OperatorConstants {
    public static final int DRIVER_PORT = 0;
    public static final int OPERATOR_PORT = 1;

    private OperatorConstants() {}
  }

  public static final class HopperConstants {
    public static final double MOTORSPEED = 1.0; // 0.9
    public static final double INDEXER_CURRENT_LIMIT = 30;
    public static final double HOPPER_CURRENT_LIMIT = 40;
   // TODO: Add back once we know the bus name
   // NOPMD public static final CANBus CANBUS = new CANBus("rio");

    private HopperConstants() {}
  }

  public static final class IntakeConstants {
    public static final int CURRENT_LIMIT = 30;
    public static final double INTAKE_MOTOR_SPEED = 1.0;
    // TODO: Add back once we know the bus name
    // NOPMD public static final CANBus CANBUS = new CANBus("rio");
    public static final double PIVOT_SPEED = 0.35;
    public static final double ANGLE_UP = 190; // random values for now until testing
    public static final double ANGLE_DOWN = 296; // same as above

    public static final class PIDConstants {
      public static final double P = 2;
      public static final double I = 0;
      public static final double D = 0;

      private PIDConstants() {}
    }

    public static final int OPERATOR_CONTROLLER_PORT = 1;

    private IntakeConstants() {}
  }

  public static final class ShooterConstants {
    public static final int CURRENT_LIMIT = 30;
    public static final double INDEXER_MOTOR_SPEED = 1.0; // 0.9
    public static final double SHOOTER_MOTOR_SPEED = -0.55;
    public static final double SHOOTER_CRUISE_SPEED = -0.05;
    public static final double ANGLE_MOTOR_SPEED = 0.1;

    // TODO: Add back once we know the bus name
    // NOPMD public static final CANBus CANBUS = new CANBus("rio");

    public static final class PIDConstants {
      public static final double P = 0.1; // 0.11 for speed 0.7 volts distance approx 150 angle 10
      public static final double I = 0;
      public static final double D = 0.0002; // 0.0001

      private PIDConstants() {}
    }

    public static final class FFConstants {
      public static final double S = 0.13052;
      public static final double V = 0.11939;

      private FFConstants() {}
    }

    private ShooterConstants() {}
  }

  private Constants() {}
}
// pls let me merge
