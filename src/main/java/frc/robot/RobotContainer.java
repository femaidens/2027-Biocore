// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.Drive;
import frc.robot.subsystems.DriveConstants;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.Selectable;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.RunCommand;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;
import org.wpilib.epilogue.Logged;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
 @Logged
 public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  //private final ExampleSubsystem m_exampleSubsystem = new ExampleSubsystem();

  // Replace with CommandDualShock4Controller or CommandJoystick if needed
  private final CommandXboxController driveJoy =
      new CommandXboxController(OperatorConstants.DRIVER_PORT);

       private final CommandXboxController operJoy =
      new CommandXboxController(OperatorConstants.OPERATOR_PORT);

      private final Drive drive;

      //private final Pose2d kClimbPose;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
        drive = new Drive();

        // kClimbPose = new Pose2d(

        // );
        
        configureBindings();
        configureDefaultCmds();
        configureAuton();
  }
 private void configureDefaultCmds() {
        drive.setDefaultCommand(
                new RunCommand(
                        () -> drive.driveRatio(
                                () -> MathUtil.applyDeadband(-driveJoy.getLeftY(), 0.1),
                                () -> MathUtil.applyDeadband(-driveJoy.getLeftX(), 0.1),
                                () -> MathUtil.applyDeadband(-driveJoy.getRightX(), 0.1)),
                        drive));
 }
  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * org.wpilib.command2.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link org.wpilib.command2.button.CommandDualShock4Controller
   * PS4} controllers or {@link org.wpilib.command2.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    driveJoy.rightBumper().onTrue(
      drive.runOnce(() -> drive.zeroHeading())
    );
  }
    public void configureAuton(){
    }
  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return Commands.none();
  }
}
