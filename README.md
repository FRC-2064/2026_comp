# Bandit — FRC Team 2064 (2026 REBUILT)

Competition robot code for **Bandit**, built by **FRC Team 2064 (The Panther Project)** for the 2026 *FIRST* Robotics Competition game, **REBUILT**.

- **Website:** [2064.team/robots](https://2064.team/robots)
- **Tech Binder:** [2026 Tech Binder](https://docs.google.com/document/d/1sJ4UnWthWbwBFwkm89uRD-Exee4FkW7oc9Mlz8DmQvg/edit?usp=sharing)
- **CAD:** [Onshape Assembly](https://cad.onshape.com/documents/5b72bea013e0485426248771/w/a6706dce8e0757b4d74fa663/e/da1841d28b7f0eaf726a88fd?renderMode=0&uiState=6a0b50af524d70d4d1)

> **Season Highlights:** Industrial Design Award winner at Waterbury District Event. Low-profile SDS MK5N swerve chassis built for Trench traversal, extendable rack-and-pinion intake, spindexer/kicker, and a PhotonVision-tracked turret shooter with dual-ratio CRT encoders and SDS brass flywheels.

---

## Architecture Overview

The robot uses WPILib's command-based framework with a **Phoenix 6 Tuner X** swerve drivetrain on a dedicated `Comp` CANivore bus, **triple-camera PhotonVision** multi-tag AprilTag pose fusion, a **YAMS** turret and hood with **EasyCRT** dual-encoder absolute homing, and a centralized `Superstructure` state machine.

```text
src/main/java/frc/robot/
├── Main.java
├── Robot.java                         # Lifecycle hooks & Hub Shift telemetry updates
├── RobotContainer.java                # Subsystems, NamedCommands, AutoChooser, Xbox bindings
├── Telemetry.java                     # CTRE SignalLogger & NT4 swerve telemetry
├── commands/
│   └── BasicCommands.java             # PathPlanner AutoCommands and TeleopCommands factories
├── generated/
│   └── TunerConstants.java            # Phoenix 6 Tuner X swerve configuration
├── subsystems/
│   ├── Superstructure.java            # State machine coordinating intake, indexer, and shooter
│   ├── collection/
│   │   ├── CollectionConstants.java   # Intake, spindexer, and kicker CAN IDs & limits
│   │   ├── IntakeExtension.java       # Rack-and-pinion TalonFX Motion Magic extension
│   │   ├── IntakeRollers.java         # FOC duty-cycle intake roller
│   │   └── Indexer.java               # CANivore TalonFX spindexer + dual-SparkFlex kicker
│   ├── drive/
│   │   ├── CommandSwerveDrivetrain.java # Phoenix 6 swerve subsystem + PathPlanner AutoBuilder
│   │   └── vision/
│   │       ├── Vision.java            # Multi-camera PhotonVision manager + VisionSystemSim
│   │       ├── PVCamera.java          # Multi-tag PnP estimator with distance-scaled std devs
│   │       ├── VisionCamera.java      # Camera & VisionMeasurement interface
│   │       └── VisionConstants.java   # Camera transforms, filtering, and sim calibration
│   └── shooter/
│       ├── ShooterConstants.java      # Turret, hood, and flywheel CAN IDs, geometry, & gains
│       ├── Turret.java                # YAMS turret pivot + 13T/14T EasyCRT absolute seeding
│       ├── Hood.java                  # YAMS adjustable hood pivot (0°–19.5°)
│       └── Flywheel.java              # Dual-TalonFX brass flywheel (VelocityTorqueCurrentFOC)
└── utils/
    ├── AllianceFlip.java              # Red/Blue field pose symmetry helpers
    ├── FieldConstants.java            # 2026 REBUILT field geometry & AprilTag layouts
    ├── HubShiftUtil.java              # FMS hub-shift schedule & countdown dashboard telemetry
    ├── RobotConstants.java            # CANivore bus, drive limits, and fixed shot presets
    ├── ShooterCalc.java               # Pose-to-Hub / pass targeting & empirical shot interpolation
    └── liana/
        └── LianaHelpers.java          # Live NetworkTables shot trim offsets via Liana
```

---

## Hardware & CAN Map

| Subsystem | Hardware | CAN Bus | CAN ID(s) | Notes |
| --- | --- | --- | --- | --- |
| **Drivetrain** | 4x SDS MK5N (Kraken drive + steer, CANcoder) + Pigeon 2 | `Comp` (CANivore) | FL `15`/`25`/`5`, FR `12`/`22`/`2`, BL `13`/`23`/`3`, BR `14`/`24`/`4`, IMU `60` | Generated via Phoenix 6 Tuner X |
| **Intake Extension** | 1x CTRE TalonFX | `Comp` (CANivore) | `32` | 12:1 rack-and-pinion, Motion Magic (`0.0` stow / `0.93` rot extend) |
| **Intake Rollers** | 1x CTRE TalonFX | roboRIO | `33` | Open-loop FOC duty cycle |
| **Indexer** | 1x CTRE TalonFX (spindexer) + 2x REV SparkFlex (kicker) | `Comp` / roboRIO | Spindexer `44`, Kicker `45` (leader) & `46` (follower) | Reverses kicker briefly (`0.25 s`) after shooting to clear jam risk |
| **Turret** | 1x Kraken X44 (TalonFX) + 2x CANcoder | roboRIO | Motor `30`, Encoders `50` (13T) & `51` (14T) | 32:1 reduction, 80T ring, EasyCRT absolute position on boot |
| **Hood** | 1x Kraken X44 (TalonFX) | roboRIO | `31` | 32:1 total reduction, `0°–19.5°` range |
| **Flywheel** | 2x CTRE TalonFX (SDS brass flywheels) | roboRIO | Leader `28`, Follower `29` | Opposed `VelocityTorqueCurrentFOC`, up to `5500 RPM` |
| **Vision** | 3x PhotonVision cameras (`leftCam`, `rightCam`, `centerCam`) | NetworkTables | — | Multi-tag PnP with single-tag ambiguity (`<= 0.2`) & distance (`<= 6 m`) filtering |

---

## Controls

### Driver (Xbox Controller — Port 0)

| Input | Action |
| --- | --- |
| **Left Stick / Right Stick X** | Field-centric swerve drive (automatically scaled during intake) |
| **Left Trigger (hold)** | Extend intake & run rollers (`INTAKE`) |
| **Right Trigger (hold)** | Spin up shooter, aim turret/hood, stow intake & feed (`SHOOT`) |
| **Left + Right Trigger (hold)** | Continuous intake + shoot (`SNOWBLOW`) |
| **Left Bumper (hold)** | Extend intake and reverse rollers + indexer (`OUTTAKE`) |
| **A** | Stow intake extension |
| **X (hold)** | X-lock swerve wheels (`SwerveDriveBrake`) |

### Operator (Xbox Controller — Port 1)

| Input | Action |
| --- | --- |
| **A** | Select **Tower** manual shot preset (`90°` turret, `8°` hood, `4550 RPM`) |
| **B** | Select **Human Player** manual shot preset (`135°` turret, `10°` hood, `5250 RPM`) |
| **X** | Select **Depot** manual shot preset (`64°` turret, `10°` hood, `5250 RPM`) |
| **Left Bumper** | Select **Left Trench** manual shot preset (`180°` turret, `8°` hood, `5500 RPM`) |
| **Right Bumper** | Select **Right Trench** manual shot preset (`0°` turret, `8°` hood, `5500 RPM`) |
| **Y** | Toggle turret mode (`AUTO` vision tracking ↔ `MANUAL` preset angle) |
| **Left Trigger** | Toggle shooter mode (`AUTO` distance lookup ↔ `MANUAL` preset RPM/hood) |

Live trim adjustments for flywheel RPM, hood angle, and turret angle can also be applied over NetworkTables through Team 2064's **Liana** control board (`/Liana/...`).

---

## Autonomous Routines

PathPlanner autos live in `src/main/deploy/pathplanner/autos/` and are selectable from SmartDashboard (`Auto Chooser`):

- `C - Depot`
- `C - Tower`
- `LT - CS, D`
- `LT - D`
- `LT - FS, CS`
- `LT - FS, CS, D`
- `LT - FS, D`

---

## Building & Simulation

Requires **WPILib 2026** (Java 17):

```bash
# Build robot code and run checks
./gradlew build

# Launch desktop robot simulation (includes PhotonVision sim)
./gradlew simulateJava
```

> **Archival Note:** This repository is a cleaned, read-only release of Bandit's 2026 competition codebase (based on competition `main`). Original tuned hardware constants, shot tables, and PathPlanner competition autos are preserved; unused files, typos, and clear logic bugs (such as the shadowed EasyCRT solver field, discarded YAMS command calls, and unread manual shooter mode) have been cleaned up for readability.
