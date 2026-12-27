package frc.robot.autos;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.RunCommand;
import org.wpilib.command2.SequentialCommandGroup;
import frc.robot.commands.Shooting;
import frc.robot.subsystems.AutoShooter;
import frc.robot.subsystems.Hopper;

public class ShootTrench extends SequentialCommandGroup {
    public ShootTrench(Shooting shooting, AutoShooter autoshooter, Hopper hopper) {
        addCommands(
                Commands.sequence(
                        autoshooter.resetMotorPositionCmd(),
                        autoshooter.shootTrenchCmd().withTimeout(3),

                        Commands.parallel(
                                autoshooter.shootTrenchCmd(),
                                shooting.prepareShotAuto(hopper)).withTimeout(8),

                        autoshooter.stopShooterMotorCmd(),
                        hopper.stopIndexerMotorCmd(),
                        hopper.stopSpindexer()).handleInterrupt(() -> {
                            CommandScheduler.getInstance().schedule(
                                    Commands.sequence(
                                            autoshooter.stopShooterMotorCmd(),
                                            autoshooter.stopAngleMotorCmd(),
                                            hopper.stopIndexerMotorCmd(),
                                            hopper.stopSpindexer()));
                        }));
    }
}
