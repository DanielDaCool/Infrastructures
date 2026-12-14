# Infrastructures

A Java/WPILib code library for FRC swerve robots: path following, swerve kinematics and vision-fused pose estimation.

Written by [Daniel Skvirski](https://github.com/DanielDaCool), programmer on FRC team 5635 (Demacia).

## What it is

Infrastructures is three self-contained modules that a swerve robot project can copy in and use. It was written as a cleaner replacement for parts of the team's `DemaciaCode` robot code (the Kinematics and RobotPose modules are written as drop-in or migration targets for it).

It is aimed at FRC programmers who already have a working swerve drivetrain and want path following, better kinematics or pose estimation without writing them from scratch. It is not published as a vendor library or Maven package: you copy the package you want into your project (see [Using it](#using-it-in-a-robot-project)).

> [!WARNING]
> The Path module has been unit-tested and run in simulation only. It has not been run on a real robot, and its default constants are starting values, not tuned values. The repo has no tests for the Kinematics or RobotPose modules.

## Modules

| Module | Package | What it does | Guide |
|---|---|---|---|
| Path | `frc.robot.Path` | Distance-based path planner and follower | [Path/README.md](Infrastructures/src/main/java/frc/robot/Path/README.md), [design](docs/Path-design.md), [plain-language walk-through](docs/Path-explained.md) |
| Kinematics | `frc.robot.Kinematics` | Swerve kinematics and an acceleration limiter | [Kinematics/README.md](Infrastructures/src/main/java/frc/robot/Kinematics/README.md), [design](docs/Kinematics-design.md) |
| RobotPose | `frc.robot.RobotPose` | Odometry plus vision pose estimation | [RobotPose/README.md](Infrastructures/src/main/java/frc/robot/RobotPose/README.md), [design](docs/RobotPose-design.md) |

Each module is independent: Kinematics and RobotPose each state that they do not need the other modules.

## Features

### Path (`Infrastructures/src/main/java/frc/robot/Path/`)

- Build a path from points in meters (`Point`, `Path`). Corners are rounded with arcs (`Arc`, `Line`, `Segment`), either with a chosen radius or an automatic one derived from `MAX_VELOCITY` and `MAX_RADIAL_ACCELERATION`.
- Per-point heading (`withAngle`), stop points with an optional wait (`stop`, `stop(seconds)`).
- `FollowPathCommand` drives the path using your own pose supplier, field-speeds supplier and field-relative drive consumer. `progress()` can be used for triggers.
- Alliance flip: write paths for blue; the command flips them on red, by rotation or mirroring (`PathConfig.MIRRORED_FIELD`).
- Load paths and autos from JSON in `src/main/deploy/paths` and `src/main/deploy/autos` (`PathLoader`, `AutoLoader`). The README refers to a "path designer app" that writes these files; no such app is in this repo.
- Per-path speed, acceleration and turn-rate limits (see the commit history and the Path guide).

### Kinematics (`.../Kinematics/`)

- `DemaciaKinematics`: same constructor and methods as the `DemaciaCode` class of that name, so adopting it is an import change. Optional higher levels use measured module states and feed-forwards. Per its guide it discretizes over loop time and latency, scales wheel speed by measured module angle, and desaturates while preserving the drive/turn ratio.
- `SwerveAccelerationLimiter`: limits how fast the field-relative velocity setpoint changes (skid, forward and tilt limits).
- Settings in `KinematicsConfig`.
- The Kinematics guide reports simulated average distance from the path of 36 cm (old kinematics) down to 12 cm (all three levels). These are the repo's own simulation numbers, documented in [docs/Kinematics-design.md](docs/Kinematics-design.md); they are not robot measurements.

### RobotPose (`.../RobotPose/`)

- `RobotPose`, `DemaciaPoseEstimator`, `DemaciaOdometry`: swerve odometry and gyro fused with vision, with each vision frame applied at its capture time (latency compensation).
- Vision sources under `Vision/VisionTypes/`: Limelight MegaTag2 (`LimelightTagCamera3d`), Limelight 2D (`LimelightTagCamera2d`), PhotonVision (`PhotonVision`) and Meta Quest via QuestNav (`Quest`, `QuestFrameFilter`), configured through `VisionConfig`.
- Frame jump filter with recovery, tilt-aware trust of wheel motion, `getFuturePose` for shooting on the move (as described in the module guide).
- Optional high-rate odometry thread for CTRE hardware (`PhoenixOdometryThread`; 250 Hz on CAN FD, 100 Hz on CAN 2.0).
- `PoseLogger` interface for dashboard entries and alerts.

### Examples

`Infrastructures/src/main/java/frc/robot/example/` has `ExampleChassis` and `ExampleSwerveWithPose`, which show the three modules wired together. `Robot.java` contains placeholder wiring so the project runs without a chassis.

## Architecture

```
Drivetrain (your code)
   |  module states, gyro                 ^ field-relative speeds
   v                                      |
RobotPose  --- pose, field speeds --->  Path (FollowPathCommand)
(odometry + vision fusion)                |
                                          v  chassis speeds
                              Kinematics (DemaciaKinematics,
                              SwerveAccelerationLimiter) -> module states
```

The modules do not call each other. They connect through your drivetrain: RobotPose provides the pose, Path consumes suppliers and produces field-relative speeds, Kinematics turns chassis speeds into module states. `ExampleSwerveWithPose` shows one way to wire this.

```
.
├── docs/                      design notes (Kinematics, Path, RobotPose) and a library plan
└── Infrastructures/           the Gradle (GradleRIO) project
    ├── vendordeps/
    └── src/
        ├── main/java/frc/robot/
        │   ├── Kinematics/
        │   ├── Path/
        │   ├── RobotPose/     (Estimation/, Vision/)
        │   └── example/
        └── test/java/frc/robot/   Path unit tests and a swerve simulation harness (sim/)
```

## Requirements

Taken from `Infrastructures/build.gradle` and `Infrastructures/vendordeps/`.

| Dependency | Version | Needed by |
|---|---|---|
| WPILib / GradleRIO | 2026.2.1 | All |
| Java | 17 | All |
| WPILib New Commands | 2026 | Path, examples |
| CTRE Phoenix 6 | 26.3.0 | `PhoenixOdometryThread` |
| QuestNavLib | 2026-2.2.0 | `Quest` source |
| PhotonLib | v2026.3.4 | `PhotonVision` source |
| PathPlannerLib | 2026.1.2 | Present in vendordeps; not used by the library modules |
| LimelightHelpers | bundled in source | Limelight sources |

Kinematics needs no vendor libraries.

## Using it in a robot project

1. Pick the module(s) you need and copy the package folder from `Infrastructures/src/main/java/frc/robot/` into your project, keeping the package path.
2. For RobotPose, install the vendor libraries for the sources you use (Phoenix 6, QuestNav, PhotonLib). Their vendordep JSON files are in `Infrastructures/vendordeps/`.
3. Follow the module guide linked above. Minimal Path example:

```java
Path path = new Path(new Point(1, 2), new Point(3, 4).withRadius(0.5), new Point(5, 2));
new FollowPathCommand(path, swerve::getPose, swerve::getFieldSpeeds,
    swerve::driveFieldRelative, swerve).schedule();
```

Points are in meters on the blue-alliance side. The command does not reset your pose, and finishes with an error if the robot starts more than 0.5 m from the first point. Set the constants in `PathConfig` for your robot and season.

Kinematics: change the import to `frc.robot.Kinematics.DemaciaKinematics`, then optionally pass measured module states and add feed-forwards (levels 2 and 3 in its guide).

## Build and test

From `Infrastructures/`:

```
./gradlew build
./gradlew simulateJava
```

On Windows, set `JAVA_HOME` to the WPILib 2026 JDK first (`C:\Users\Public\wpilib\2026\jdk` by default); a system Java 21 crashed the HAL during development. The test sources cover Path (`ArcTest`, `LineTest`, `PointTest`, `PathTest`, `PathLoaderTest`, `AutoLoaderTest`, `PathSimTest`) and use a swerve simulation harness in `src/test/java/frc/robot/sim/`.

## Status

- Path: implemented and tested in simulation, not yet run on a robot (see the warning above).
- Kinematics and RobotPose: documented with simulation results in their design docs; no unit tests in this repo. Whether they have run on a robot is not stated in the repo.
- `docs/library-plan.md` describes a plan to publish the code as an importable library like a vendor library. It is marked as a plan awaiting approval; this has not been done.

## Built with AI assistance

This library was built with substantial AI assistance (Claude, through Claude Code). AI agents drafted parts of the design documents, the Java implementation, the JUnit tests and the module guides; I directed and reviewed the work. One commit in the history is authored by Claude.

## License

The project is built on the WPILib template and includes the WPILib license: [Infrastructures/WPILib-License.md](Infrastructures/WPILib-License.md). There is no separate license file for the library's own code.
