# Infrastructures

[![WPILib](https://img.shields.io/badge/WPILib-2026.2.1-blue)](https://docs.wpilib.org/)
[![Java](https://img.shields.io/badge/Java-17-orange)](https://adoptium.net/)

FRC robot code infrastructure: path planning and following, swerve kinematics, and pose estimation.

Each module lives on its own branch:

- [Paths](https://github.com/DanielDaCool/Infrastructures/tree/Paths) — path planner and follower
- [Kinematics](https://github.com/DanielDaCool/Infrastructures/tree/Kinematics) — swerve kinematics
- [RobotPose](https://github.com/DanielDaCool/Infrastructures/tree/RobotPose) — pose estimation

The `development` branch merges all modules together with an example robot project.

## Path module

A distance-based path planner and follower for FRC swerve robots. You give it the points the robot must drive through. The path passes through every point where it turns (each corner, stop and end point), with rounded arcs at the corners. A command drives the robot along it, using the pose and field speeds from your own drivetrain.

> [!WARNING]
> **Status: implemented, unit-tested in simulation, not yet run on a robot.** The default numbers are starting values, not tuned values.

> [!NOTE]
> The student guide (full API, headings, constants, troubleshooting) is
> [Infrastructures/src/main/java/frc/robot/Path/README.md](Infrastructures/src/main/java/frc/robot/Path/README.md).
> The math is in [docs/Path-design.md](docs/Path-design.md); a plain-language walk-through is in
> [docs/Path-explained.md](docs/Path-explained.md).

### Build a path

Points are in meters, in field coordinates on the blue-alliance side. The last point is always a stop.

```java
Path path = new Path(new Point(1, 2), new Point(3, 4), new Point(5, 2));
```

| Call | What it does |
|---|---|
| `new Point(x, y)` | A point |
| `.withAngle(Rotation2d)` | The robot faces this way at this point. The robot turns smoothly between angle points |
| `.withRadius(r)` | Corner circle radius `r` m (default: automatic, `MAX_VELOCITY² / MAX_RADIAL_ACCELERATION`, shrunk to fit) |
| `.stop()` | Stop exactly on this point |
| `.stop(seconds)` | Stop, then wait that many seconds |

```java
// heading on a point, and a wide corner
Path path = new Path(
    new Point(1, 2).withAngle(Rotation2d.fromDegrees(0)),
    new Point(3, 4).withRadius(0.5),
    new Point(5, 2));

// stop on a point for 1.5 s, then continue
Path stopping = new Path(new Point(1, 2), new Point(4, 2).stop(1.5), new Point(7, 4));
```

A stop point is a sharp corner: the path arrives and leaves on straight lines. `Point` is immutable; `withAngle` and the other `withX` calls return a new object, so chain the calls.

### Create and run the command

Make a new command each time autonomous starts. A command can be used in only one composition.

```java
FollowPathCommand follow = new FollowPathCommand(
    path, swerve::getPose, swerve::getFieldSpeeds, swerve::driveFieldRelative, swerve);
follow.schedule();
```

The suppliers give the pose and the measured field-relative speeds; the consumer takes field-relative speeds. The command does not reset your pose: put the robot on the first point. If it is more than 0.5 m away, the command reports an error and finishes without driving.

### Alliance flip

Write every path for the blue alliance. On red, the command flips the path once when it starts. `PathConfig.MIRRORED_FIELD` picks the mode and is set per season: `false` rotates the field 180 degrees about its center, `true` mirrors it across `x = L / 2`, with `L` the field length from WPILib's AprilTag layout for the season.

### Progress triggers

`progress()` goes from 0 at the start to 1 at the end and never decreases during a run.

```java
new Trigger(() -> follow.progress() > 0.7).onTrue(intake.deployCommand());
```

The trigger's command must not require the drivetrain, or it cancels the path.

### Path files

`PathLoader.load("name")` reads `src/main/deploy/paths/name.json` (written by the path designer app) and returns a `Path`. Load paths when the robot starts, not in auto: a bad file throws with the file name and point index. `AutoLoader.load("name")` reads `src/main/deploy/autos/name.json` (an ordered list of path names) and returns the paths in order; run them with a `FollowPathCommand` each in a `SequentialCommandGroup`. The file format is in the [student guide](Infrastructures/src/main/java/frc/robot/Path/README.md#path-files).

## Kinematics module

Swerve kinematics for FRC robots. It converts the requested chassis speeds (forward, sideways, turn) into a state for each swerve module, and keeps the robot on its path when it drives and spins at the same time. It is a drop-in replacement for DemaciaCode's `DemaciaKinematics`: existing chassis code keeps working unchanged.

> [!NOTE]
> The full design, the math, simulation results and every setting are documented in
> [docs/Kinematics-design.md](docs/Kinematics-design.md).

### Requirements

| Dependency | Version |
|---|---|
| [WPILib / GradleRIO](https://docs.wpilib.org/) | 2026.2.1 |
| Java | 17 |
| Vendor libraries | None |

This package is self-contained: it does not need RobotPose or Path.

### Getting started

Adoption is split into three levels. Each level works on its own, and each one makes the robot follow its path more closely.

**Level 1: change the import**

```java
import frc.robot.Kinematics.DemaciaKinematics;
```

**Level 2: pass the measured module states**

In `Chassis.setVelocities`, pass the measured module states:

```java
SwerveModuleState[] states = demaciaKinematics.toSwerveModuleStates(speeds, getModuleStates());
```

**Level 3: add the feed-forwards**

The feed-forwards tell the motors in advance how the speed and the angle are about to change, so they do not lag. Level 3 requires level 2.

## RobotPose module

Field-relative pose estimation for FRC swerve robots. RobotPose combines swerve odometry and the gyro with Limelight cameras (MegaTag2 or 2D), PhotonVision cameras and a Meta Quest running QuestNav, and returns one pose for autos, aiming and driving.

### Requirements

| Dependency | Version | Used for |
|---|---|---|
| [WPILib / GradleRIO](https://docs.wpilib.org/) | 2026.2.1 | Core |
| Java | 17 | Core |
| WPILib New Commands | 2026 | Core |
| [CTRE Phoenix 6](https://v6.docs.ctr-electronics.com/) | 26.3.0 | `PhoenixOdometryThread` |
| [QuestNavLib](https://questnav.gg/) | 2026-2.2.0 | `Quest` source |
| [PhotonLib](https://docs.photonvision.org/) | v2026.3.4 | `PhotonVision` source |
| [PathPlannerLib](https://pathplanner.dev/) | 2026.1.2 | In the project vendordeps; not used by `RobotPose` |
| [LimelightHelpers](https://github.com/LimelightVision/limelightlib-wpijava) | Bundled | Limelight sources |

### Installation

1. Copy [`Infrastructures/src/main/java/frc/robot/RobotPose`](Infrastructures/src/main/java/frc/robot/RobotPose) into your robot project, keeping the same package path.
2. Install the **Phoenix 6**, **QuestNav** and **PhotonLib** (PhotonVision cameras) vendor libraries (WPILib → Manage Vendor Libraries). The vendordep files are in [`Infrastructures/vendordeps`](Infrastructures/vendordeps).
3. Follow [Getting started](#getting-started).

> [!NOTE]
> The full student guide with examples, getting started, vision source configs, and calibration is in
> [Infrastructures/src/main/java/frc/robot/RobotPose/README.md](Infrastructures/src/main/java/frc/robot/RobotPose/README.md).
> The design doc with simulation numbers and the full tuning table is in [docs/RobotPose-design.md](docs/RobotPose-design.md).

## Build

Run these from the [`Infrastructures`](Infrastructures) directory:

```
./gradlew build
./gradlew simulateJava
```

On Windows, set `JAVA_HOME` to the WPILib 2026 JDK before running Gradle.

## Project structure

```
.
├── README.md
├── docs/
│   ├── Kinematics-design.md
│   ├── Path-design.md
│   ├── Path-explained.md
│   └── RobotPose-design.md
└── Infrastructures/src/main/java/frc/robot/
    ├── Kinematics/
    │   ├── README.md
    │   ├── DemaciaKinematics.java
    │   ├── KinematicsConfig.java
    │   ├── KinematicsUtilities.java
    │   └── SwerveAccelerationLimiter.java
    ├── Path/
    │   ├── README.md
    │   ├── PathConfig.java
    │   ├── Point.java
    │   ├── Path.java
    │   ├── Segment.java
    │   ├── Line.java
    │   ├── Arc.java
    │   ├── PathFollower.java
    │   └── FollowPathCommand.java
    ├── RobotPose/
    │   ├── README.md
    │   ├── RobotPose.java
    │   ├── PoseLogger.java
    │   ├── Estimation/
    │   │   ├── DemaciaOdometry.java
    │   │   ├── DemaciaPoseEstimator.java
    │   │   └── PhoenixOdometryThread.java
    │   └── Vision/
    │       ├── VisionSource.java
    │       ├── BaseVisionSource.java
    │       ├── VisionConfig.java
    │       ├── TimestampedVisionMeasurement.java
    │       ├── VisionTypes/
    │       │   ├── LimelightTagCamera2d.java
    │       │   ├── LimelightTagCamera3d.java
    │       │   ├── PhotonVision.java
    │       │   ├── Quest.java
    │       │   └── QuestFrameFilter.java
    │       └── visionConfigs/
    │           └── *Config.java
    └── example/
        └── ExampleSwerveWithPose.java Path example (also uses Kinematics and RobotPose)
```

## License

The project is built on the WPILib template and uses the WPILib license. See
[WPILib-License.md](Infrastructures/WPILib-License.md).