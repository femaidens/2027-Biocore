// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/** Add your docs here. */
public final class Ports {
  public static final class ShooterPorts {
    public static final int SHOOTER_MOTOR = 14;
    public static final int INDEXER_MOTOR = 6;
    public static final int ANGLE_MOTOR = 16;
    public static final int ENCODER = 7; // unsure

    private ShooterPorts() {}
  }

  public static final class DrivetrainPorts {
    public static final int FRONT_LEFT_DRIVE = 13;
    public static final int REAR_LEFT_DRIVE = 10;
    public static final int FRONT_RIGHT_DRIVE = 11;
    public static final int REAR_RIGHT_DRIVE = 12;

    public static final int FRONT_LEFT_TURN = 9;
    public static final int REAR_LEFT_TURN = 20;
    public static final int FRONT_RIGHT_TURN = 15;
    public static final int REAR_RIGHT_TURN = 4;

    public static final int FRONT_LEFT_CANCODER = 0;
    public static final int FRONT_RIGHT_CANCODER = 3;
    public static final int REAR_LEFT_CANCODER = 1;
    public static final int REAR_RIGHT_CANCODER = 2;

    public static final int GYRO_ID = 8;

    private DrivetrainPorts() {}
  }

  public static final class IntakePorts {
    public static final int INTAKE_MOTOR = 1;
    public static final int ANGLE_MOTOR = 7;
    // public static final int FOLLOWER_INTAKE_MOTOR = 0; //unsure
    public static final int ENCODER = 6; // unsure

    private IntakePorts() {}
  }

  public static final class HopperPorts {
    // // public static final int INDEX_MOTOR = 0;
    // public static final int BEAM_BREAK = 1;
    public static final int HOPPER_MOTOR = 0;

    private HopperPorts() {}
  }

  private Ports() {}
}
