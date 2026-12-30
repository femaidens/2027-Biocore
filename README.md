# 2027-Biocore

[![Java CI with Gradle](https://github.com/femaidens/2027-Biocore/actions/workflows/gradle.yml/badge.svg?branch=main)](https://github.com/femaidens/2027-Biocore/actions/workflows/gradle.yml)

Robot code for FRC Team 2265, the Fe Maidens, for the 2027 game, Biocore.

## Structure
Our robot code is centered around [RobotContainer.java](src/main/java/frc/robot/RobotContainer.java), where the subsystems are created and the controller buttons are set up.

- **[RobotContainer.java](src/main/java/frc/robot/RobotContainer.java)** Add new subsystems, button bindings, default commands and autos here.
- **[Robot.java](src/main/java/frc/robot/Robot.java)** Runs the code for each mode (autonomous, teleop, etc.). Most changes belong in RobotContainer instead.
- **[Constants.java](src/main/java/frc/robot/Constants.java)** Controller ports and constants for each mechanism, such as speeds, current limits and PID values.
- **[Ports.java](src/main/java/frc/robot/Ports.java)** Motor, encoder and gyro IDs. Update this when the wiring changes.
- **[subsystems](src/main/java/frc/robot/subsystems)** One file for each mechanism. Add new mechanisms here.
  - **[Drive.java](src/main/java/frc/robot/subsystems/Drive.java)** The swerve drivetrain: driving, gyro and position tracking.
  - **[ModuleKraken.java](src/main/java/frc/robot/subsystems/ModuleKraken.java)** One swerve module, with its drive motor, turn motor and encoder.
  - **[DriveConstants.java](src/main/java/frc/robot/subsystems/DriveConstants.java)** Drivetrain measurements, speeds and PID values. Update this for each new drivetrain.
- **[vendordeps](vendordeps)** Vendor libraries, such as Phoenix 6.

## Build
You need WPILib 2027 installed. This also formats the code and checks it with PMD.
```
./gradlew build
```

## Deploy
Connect to the robot first.
```
./gradlew deploy
```

## Simulate
```
./gradlew run
```
