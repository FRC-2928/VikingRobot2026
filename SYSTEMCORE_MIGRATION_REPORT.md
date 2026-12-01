# VikingRobot2026 Systemcore Migration Report

## Summary

This document records the changes made while importing the 2026 VikingRobot project to WPILib 2027 Alpha 8 and the Systemcore platform.

- Source repository: `https://github.com/FRC-2928/VikingRobot2026.git`
- Migration branch: `imported-to-system-core`
- Original comparison branch: `main`
- WPILib version: `2027.0.0-alpha-8`
- Java language version: Java 25
- Gradle version: 9.4.1
- Target platform: Systemcore (`linuxsystemcore`)

The intent of the migration was to preserve the 2026 project structure and robot behavior while making only the changes required by the 2027 WPILib, Systemcore, and compatible vendor APIs.

## Migration commits

| Commit | Description |
| --- | --- |
| `bac2208` | Imported the robot code for WPILib 2027 and Systemcore. |
| `e035596` | Restored proper 2027 vendor dependency files and updated BLine. |
| `8614d45` | Preserved the original climber command structure and two-motor controller rumble behavior. |

## Build system changes

### GradleRIO and Java

- Updated GradleRIO to `2027.0.0-alpha-8`.
- Updated the Gradle wrapper to Gradle 9.4.1.
- Changed Java source and target compatibility to Java 25.
- Added a Java 25 Gradle toolchain declaration. This allows Gradle to start from the system's Java 21 installation and automatically select the installed Java 25 compiler.
- Replaced the roboRIO/Athena deployment target with the Systemcore deployment target.
- Changed the deploy directory to `/home/systemcore/deploy`.
- Replaced Athena native dependency configurations with Systemcore native configurations.
- Updated the WPILib local Maven directory identifier to `2027_alpha7`. Alpha 8 intentionally continues to use this vendordep compatibility identifier.

### Additional Java dependencies

Jackson is no longer supplied transitively by WPILib 2027, but `LimelightHelpers.java` still uses it. The following dependencies were therefore declared explicitly:

- `jackson-annotations:2.20`
- `jackson-core:2.20.0`
- `jackson-databind:2.20.0`

AdvantageKit's AutoLog annotation processor is also declared explicitly:

- `akit-autolog:27.0.0-alpha-7`

## Vendor dependencies

The incompatible 2026 vendordeps were replaced with Systemcore/WPILib 2027 Alpha 7/8-compatible versions.

| Library | Previous version | Migrated version | Vendordep file |
| --- | --- | --- | --- |
| AdvantageKit | 26.0.2 | 27.0.0-alpha-7 | `AdvantageKit.json` |
| BLine | v0.7.2 | 2027.0.0-beta.3 | `BLine-Lib-2027.json` |
| Choreo | 2026.0.2 | 2027.0.0-alpha-3 | `ChoreoLib2027Alpha.json` |
| Commands | WPILib New Commands 2026 | Commands V2 2027 | `CommandsV2.json` |
| PathPlanner | 2026.1.2 | 2027.0.0-alpha-4.1 | `PathplannerLibSystemCoreAlpha.json` |
| Phoenix 6 | 26.1.2 | 26.70.0-alpha-2 | `Phoenix6-26.70.0-alpha-2.json` |
| Phoenix 5 | 2026 release | Removed | Not available for the 2027 Systemcore alpha |

Phoenix 6 now resolves the required `api-cpp` and `tools` native libraries for `linuxsystemcore`. AdvantageKit resolves its `akit-wpilibio` Systemcore native library.

## WPILib package migration

WPILib 2027 moved Java packages from `edu.wpi.first.*` to `org.wpilib.*`. Imports throughout the project were updated, including:

- Math, geometry, controllers, kinematics, and units
- NetworkTables
- Driver Station and match state APIs
- Hardware and simulation APIs
- Commands v2 and command buttons
- Telemetry, tunables, fields, and utility APIs

Files whose only source change was an import/package rename retain their original class structure and logic.

## Robot lifecycle changes

- WPILib 2027 removed `robotInit()`. Its initialization logic was moved into the `Robot` constructor without changing the initialization order.
- Test mode callbacks were renamed to the new utility mode callbacks:
  - `testInit()` became `utilityInit()`.
  - `testPeriodic()` became `utilityPeriodic()`.
  - `testExit()` became `utilityExit()`.
- `Main.java` was updated to use the 2027 robot factory form required by the new startup API.
- AdvantageKit power distribution initialization now includes the Systemcore CAN bus ID and uses the uppercase `ModuleType.REV` enum.
- The removed joystick-warning suppression call was dropped because WPILib 2027 does not expose an equivalent API.

## Driver Station and match-state migration

- Replaced the 2026 `DriverStation` state and alliance accessors with `RobotState` and `MatchState`.
- Updated alliance enum values from `Red`/`Blue` to `RED`/`BLUE`.
- Updated game-specific message handling because `MatchState.getGameData()` now returns an `Optional<String>`.
- Updated mode checks for enabled, disabled, autonomous, and teleoperated operation.
- Updated Driver Station error reporting to the new JNI method signature.

## Drivetrain and CTRE Phoenix migration

### Kinematics naming changes

- Replaced `ChassisSpeeds` with `ChassisVelocities`.
- Replaced `SwerveModuleState` with `SwerveModuleVelocity` where the values represent velocity rather than position.
- Updated renamed fields such as:
  - `vxMetersPerSecond` to `vx`
  - `vyMetersPerSecond` to `vy`
  - `omegaRadiansPerSecond` to `omega`
  - CTRE `Speeds` to `Velocity`
  - CTRE `ModuleStates` to `ModuleVelocities`
- Replaced static field/robot-relative conversion functions with the new instance methods `toRobotRelative()` and `toFieldRelative()`.

### Phoenix request changes

- Replaced `ApplyFieldSpeeds` with `ApplyFieldVelocity`.
- Replaced `ApplyRobotSpeeds` with `ApplyRobotVelocity`.
- Replaced `withSpeeds()` with `withVelocity()`.
- Replaced `withDesaturateWheelSpeeds()` with `withDesaturateWheelVelocities()`.
- Updated `SwerveDriveState` construction to specify the four drivetrain modules.
- Replaced `setOperatorPerspectiveForward()` with `setOperatorForwardDirection()`.
- Updated generated drivetrain constants from a CAN bus name string to the `CANBus` object through `withNetwork()`.
- Updated vision timestamps for the new Phoenix time API, which no longer supplies `Utils.fpgaToCurrentTime()`.

### Rotation constants

WPILib's static rotation constants now use uppercase names. References were updated, including:

- `Rotation2d.kZero` to `Rotation2d.ZERO`
- `Rotation2d.kPi` to `Rotation2d.PI`

## Autonomous and path-following changes

- Updated Choreo's `AutoFactory` callback to accept a `SwerveSample` and pass its chassis velocity to the drivetrain.
- Updated BLine imports to its new `bline.*` package structure.
- Replaced BLine `FollowPath` with the Commands v2-compatible `FollowPathV2` adapter.
- Added `DriveType.SWERVE` to the BLine path builder.
- Passed the existing pose reset callback through the new BLine builder constructor.
- Retained the existing pose supplier, velocity supplier, drivetrain output callback, PID controllers, alliance flipping, autonomous path names, and autonomous command composition.

## Dashboard, telemetry, and fields

- Replaced removed `SmartDashboard` publishing with the 2027 `Telemetry` and `Tunables` APIs.
- Published the Choreo autonomous chooser using `Tunables.publish()`.
- Published drivetrain `Field2d` and module mechanism data using `Telemetry.log()`.
- Updated system log publishing to use `Telemetry.log()`.
- Replaced the old AprilTag-specific field layout classes with the new Fields library:
  - The project still loads the 2026 Rebuilt welded field.
  - Field dimensions and AprilTag pose lookups continue through the new `Field` object.
- Updated color constants to their uppercase 2027 names.

The local custom `frc.robot.utils.Alert` class is not referenced elsewhere in the project. Its removed Sendable/SmartDashboard publishing code could not be retained because those APIs no longer exist in WPILib 2027. This does not currently change runtime behavior because the class has no callers.

## Controller API changes

- Updated `CommandXboxController` access for the new `CommandGenericHID` wrapper.
- Updated Xbox button names:
  - `start()` to `menu()`
  - `back()` to `view()`
  - `povUp/Down/Left/Right()` to `dpadUp/Down/Left/Right()`
- Updated rumble enum values to uppercase names.
- WPILib 2027 removed `kBothRumble`; the code now explicitly drives both `LEFT_RUMBLE` and `RIGHT_RUMBLE` to preserve the original behavior.

## Simulation changes

- Replaced the removed `LinearSystemId.createDCMotorSystem()` calls with `Models.singleJointedArmFromPhysicalConstants()`.
- Updated `DCMotorSim` position and velocity accessors, which now return primitive doubles.
- Updated CTRE simulated rotor position and velocity inputs accordingly.
- Applied these changes to the climber, intake, hopper floor, and shooter simulations.

## Climber behavior preservation

WPILib 2027's annotations flag discarded command return values as an error. The existing `prepareClimber()` structure intentionally creates its inner command from a repeating wrapper. To keep the 2026 structure unchanged, the method was restored and annotated with:

```java
@SuppressWarnings("WPILib.NoDiscard")
```

No climber state-machine or target-height logic was otherwise changed.

## Files and project assets preserved

The following non-code content from `main` was deliberately retained unchanged rather than being lost during the import:

- README and shooter setup documentation
- Choreo project file
- Autonomous path and deploy files
- Elastic dashboard layout
- NetworkTables and simulation GUI configurations
- SysId configuration and characterization logs
- Shooter lookup and session data
- Analysis scripts
- Tuner swerve project
- Eclipse project settings

## Generated project metadata

The WPILib importer updated normal project metadata, including:

- `.gitignore`
- VS Code launch and Java settings
- WPILib preferences
- WPILib license year
- Gradle wrapper scripts and wrapper JAR
- Gradle settings and local WPILib Maven repository selection

These changes affect development tooling and the build environment, not robot logic.

## Verification performed

The migrated project was verified with:

```powershell
.\gradlew.bat clean build --console=plain
```

Result:

```text
BUILD SUCCESSFUL
8 actionable tasks: 8 executed
```

Additional validation performed:

- All vendordep files parse as valid JSON.
- The compile classpath resolves all 2027 Java vendor dependencies.
- The Systemcore release configuration resolves WPILib, Phoenix 6, and AdvantageKit native dependencies.
- The Java 25 toolchain is selected successfully when Gradle is launched using Java 21.
- No test sources are currently present, so Gradle reports `test NO-SOURCE`.
- `git diff --check` reports no whitespace errors.

## Operational requirements

- Systemcore image 14 or newer is required for WPILib Alpha 7/8 compatibility.
- CTRE devices must use firmware compatible with Phoenix 6 `26.70.x`.
- The 2027 Driver Station must be Alpha 7 or newer.
- This is alpha software and is not compatible with the roboRIO deployment target.

## Final status

The `imported-to-system-core` branch builds successfully for WPILib 2027 Alpha 8 and resolves the required Systemcore native dependencies. The original source layout, autonomous assets, subsystem organization, state machines, constants, and deploy data were retained. Source differences from `main` are limited to required platform/API migrations plus explicit compatibility adaptations documented above.
