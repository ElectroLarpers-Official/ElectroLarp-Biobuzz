# ElectroLarp-Biobuzz project index

Generated 2026-12-08, source HEAD `e95bbd4c71cdffcd0e35cdcb239ec36ad9f8fd44`. Source files were inspected directly.

## Coverage

- 207 tracked non-sensitive paths inventoried.
- 76 TeamCode Java files, 70 SDK/vendor Java files.
- 948 method/constructor declarations; 178 candidate internal dependency edges.
- [Interactive mind map](mindmap.html), [Mermaid mind map](MINDMAP.md), [machine-readable inventory and symbols](index.json).
- [Regeneration script](../../scripts/generate_context_index.py): run `python scripts/generate_context_index.py` from this checkout. It writes local documents only; Atlas refresh is a separate explicit operation.

## Architecture

`redClose` / `blueClose` and `redFar` / `blueFar` select an alliance and inherit autonomous behavior.
`teleRed` / `teleBlue` select an alliance and inherit `Tele` controls.
`CommandOpMode` runs the Ivy scheduler inside the FTC LinearOpMode lifecycle.
`Robot` constructs the follower and six mechanisms, and owns coordinated shooting and aiming.
Each `Robot.update()` clears bulk caches, updates the follower, updates aiming, then updates the shooter.
`Constants.create()` builds a PulseFollower using Pinpoint localization, Foresight and Mecanum (or NoDrivetrain).
`ShooterCalc` selects tuned/table shots and computes targets; `TurretCalc` maps turret aim; `ShotCheck` gates shooting.
`OpModeStorage.endPose` carries the last pose into a later OpMode when enabled.

## Current source facts

- Intake and transfer run together in `Intake`; the transfer motor is optional. There is no separate Transfer class.
- Mechanism actions are ordinary methods in this snapshot. `Robot.shootCycle()` wraps startShooting / delay / stopShooting in Ivy commands.
- Close autonomous uses Ivy groups and electropathing follow/pose callbacks. No direct pulse-lumen dependency is declared.
- Far autonomous and its start pose are placeholders. Close and Far use different alliance-mirroring conventions; verify geometry before field use.
- Flower and latch are optional hardware. Turret supports the temporary four-servo configuration.
- TunedShotTable combines committed points with a Control Hub CSV; this index does not read that device file.
- Historical tuning prose can be stale: current `Tuning.java` registers four tuners despite an older section saying it is blank.

## Reading routes

| Task | Start here |
|---|---|
| Autonomous paths / flower callback | auto/Close.java, auto/paths/ClosePaths.java, subsystem/Flower.java |
| Transfer / intake behavior | subsystem/Intake.java, Robot.startShooting / stopShooting |
| Driver controls | tele/Tele.java, util/input/GamepadEx.java |
| Shot accuracy | subsystem/aim/shot/ShooterCalc.java, subsystem/aim/table/TunedShotTable.java |
| Flywheel control | subsystem/Shooter.java, util/control/PIDController.java, test/FlywheelPIDFTest.java |
| Turret geometry | subsystem/Turret.java, subsystem/aim/turret/TurretCalc.java |
| Localization / drive | pedro/Constants.java, pedro/Tuning.java, pedro/procedures/ |
| Pose handoff / lifecycle | util/CommandOpMode.java, util/OpModeStorage.java |
| Device configuration | HardwareNames.java, configs/LightningLM1.xml |
| Team workflow | docs/git.md, .githooks/commit-msg, .github/workflows/ |

Paths in this table are relative to `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`, except build/config/workflow paths.

## Direct dependencies

- `org.firstinspires.ftc:Inspection:12.0.0`
- `org.firstinspires.ftc:Blocks:12.0.0`
- `org.firstinspires.ftc:RobotCore:12.0.0`
- `org.firstinspires.ftc:RobotServer:12.0.0`
- `org.firstinspires.ftc:OnBotJava:12.0.0`
- `org.firstinspires.ftc:Hardware:12.0.0`
- `org.firstinspires.ftc:FtcCommon:12.0.0`
- `org.firstinspires.ftc:Vision:12.0.0`
- `androidx.appcompat:appcompat:1.2.0`
- `com.pedropathing:revhub:3.0.2`
- `com.pedropathing:tuning:1.0.1`
- `com.pedropathing.ivy:pedro:1.1.1`
- `com.pedropathing:telemetry:1.0.0`
- `org.electrolightsftc:pulse-electropathing:2.2.0`
- `org.electrolightsftc:pulse-lumen:2.1.0`
- `dev.frozenmilk.sinister:Sloth:0.3.2`
- `com.bylazar.sloth:fullpanels:0.3.2+1.0.13`

## Build and repository structure

- `TeamCode/`: robot behavior, mechanisms, tuners, tests, Android resources.
- `FtcRobotController/`: FTC application host, SDK samples and utility OpModes; indexed separately as vendor support.
- `settings.gradle`: includes both Android modules.
- `build.gradle`, `build.common.gradle`, `build.dependencies.gradle`: plugins, shared Android configuration, declared dependencies.
- `TeamCode/build.gradle`: team module, Sloth plugin and project-local Git settings during Gradle evaluation.
- `configs/`: robot hardware configuration XML; `libs/`: bundled support artifacts; `doc/`: upstream/legal material.
- `.github/workflows/` and `.githooks/`: commit rules and pull-request automation.

## Validation and limits

Inventory and symbols were generated from tracked files, with source hashes for freshness checks.
Comments are removed before declaration extraction, preserving source line numbers. Signatures and dependency edges are heuristic.
No compile, deployment, robot run or dependency resolution was performed for this documentation task.
Local settings, credentials, keystores, hidden tool state, build output and binary contents are excluded.
Atlas stores generated summaries and symbol outlines, not complete raw source files. Re-read current sources before editing.

## TeamCode file and symbol catalog

### auto/ThreeTipClose.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/ThreeTipClose.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/ThreeTipClose.java); 124 lines; SHA-256 `96124774d7b8d91392a2f492cf98a679fba926d8cc3c1422f4a720fb88620cbc`.

Types: `ThreeTipClose` (class, line 18)

- L30: `public ThreeTipClose(Alliance a)`
- L35: `public void initialize()`
- L45: `public void initializeLoop()`
- L53: `public void onStart()`
- L60: `public void execute()`
- L72: `public void end()`
- L80: `private Command routine()`
- L105: `private Command intakeOn()`
- L112: `private Command shootCycle()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/paths/ThreeTipClosePaths.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/OpModeStorage.java`

### auto/blue/blueThreeTipClose.java

Alliance-specific autonomous registration wrapper.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/blue/blueThreeTipClose.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/blue/blueThreeTipClose.java); 13 lines; SHA-256 `9d3785c5db279fac386c5e3648fe3a1d4e881d045b8c912190f6dc0a66a4bf2e`.

Types: `blueThreeTipClose` (class, line 9)

- L10: `public blueThreeTipClose()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/ThreeTipClose.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### auto/paths/ThreeTipClosePaths.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/paths/ThreeTipClosePaths.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/paths/ThreeTipClosePaths.java); 133 lines; SHA-256 `a1aa341902da2c3e46f1286d7ed09084db94684229c7db11fe58201bf3efddb7`.

Types: `ThreeTipClosePaths` (class, line 13), `Poses` (class, line 73)

- L14: `private ThreeTipClosePaths()`
- L18: `public static PoseFactory poses(Alliance a)`
- L23: `public static Pose startPose(Alliance a)`
- L27: `public static Path intakeFlower(Alliance a)`
- L33: `public static Path intakeLoadingPollen(Alliance a)`
- L41: `public static Path shootLoadingPollen(Alliance a)`
- L46: `public static Path intake2ndFlower(Alliance a)`
- L55: `public static Path shootFlowerAndPrep(Alliance a)`
- L63: `public static Path intakeGarden(Alliance a)`
- L68: `public static Path park(Alliance a)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### auto/red/redThreeTipClose.java

Alliance-specific autonomous registration wrapper.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/red/redThreeTipClose.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/red/redThreeTipClose.java); 13 lines; SHA-256 `b3edb10963b1d621e4a4bc0b51c6e75bc56238112bfe7b8d77d855e2ffd9c65f`.

Types: `redThreeTipClose` (class, line 9)

- L10: `public redThreeTipClose()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/ThreeTipClose.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### HardwareNames.java

Central robot configuration device names.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java); 47 lines; SHA-256 `031ba15db9bfefa401168f8bc879651c3229c86a414c933789ba5861722fe63d`.

Types: `HardwareNames` (class, line 6)

- L7: `private HardwareNames()`

Internal dependency candidates: none detected

### Robot.java

Owns hardware and follower; updates aiming and flywheel; coordinates shooting, manual fallback and pose reset.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java); 621 lines; SHA-256 `c71024b299b99002b2d35a20eef4459f31544bfbe1c1fc20931fac8652ff3784`.

Types: `Robot` (class, line 39)

- L143: `public Robot(HardwareMap hardwareMap, Alliance alliance)`
- L165: `public void update()`
- L175: `public void update(Gamepad driver)`
- L184: `private void updatePose()`
- L192: `private void updateShooting()`
- L206: `private void logDrive(long nowNanos)`
- L264: `public int driveLogRows()`
- L268: `public boolean sticksIgnored()`
- L271: `public double gateSpeed()`
- L273: `public double preAimSec()`
- L276: `public String feedGateText()`
- L299: `private void logShot(long nowNanos)`
- L334: `public void manualLatch(boolean open)`
- L338: `public void setTurretOffsetOverride(double offsetDeg)`
- L342: `public void setFixedTurretAngle(double angleDeg)`
- L346: `public Double fixedTurretAngleDeg()`
- L348: `private double solveTurret(double angleDeg, double angularVelocity)`
- L357: `private void updateAiming()`
- L449: `public void setShootRequested(boolean wanted)`
- L456: `private void updateFeed()`
- L474: `private boolean feedGateOpen(boolean feeding)`
- L483: `public double gateAimErrorDeg()`
- L490: `private boolean steadyAtSpeed(boolean feeding)`
- L499: `public boolean isManual()`
- L501: `public boolean isTurretForward()`
- L502: `public void setTurretForward(boolean on)`
- L504: `public void setManual(boolean on)`
- L508: `public double manualTurretDeg()`
- L509: `public void nudgeManualTurret(double deg)`
- L514: `public static Pose resetPose(Alliance alliance)`
- L518: `public void resetPose()`
- L525: `public void resetPose2()`
- L538: `public void resetHeading()`
- L547: `public boolean headingResetButton(boolean pressed)`
- L561: `public boolean underHive()`
- L566: `public void startTeleOpDrive()`
- L572: `public void startShooting()`
- L579: `public void stopShooting()`
- L587: `public boolean isShooting()`
- L592: `public Command shootCycle()`
- L600: `public void flower(boolean down)`
- L604: `public void stop()`
- L617: `public double loopMs()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Drivetrain.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Flower.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Hood.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Intake.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Latch.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Shooter.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Turret.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/drive/DriveModel.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterConstants.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/DriveLogger.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/FollowerLocalization.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/ShotLogger.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/filter/StillFilter.java`

### auto/Close.java

Near-side autonomous sequence: shooting, pollen loading, flower approach and retreat.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/Close.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/Close.java); 169 lines; SHA-256 `379f74aec2913e4009882c38c60483d68a34157925e6e4bebb5aa3dc687b5a94`.

Types: `Close` (class, line 25)

- L44: `public Close(Alliance a)`
- L49: `public void initialize()`
- L60: `public void initializeLoop()`
- L68: `public void onStart()`
- L76: `public void execute()`
- L108: `public void end()`
- L116: `private Command routine()`
- L152: `private Command shootCycle()`
- L165: `private Command shootCycle2()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/paths/ClosePaths.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/OpModeStorage.java`

### auto/OneTip.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/OneTip.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/OneTip.java); 84 lines; SHA-256 `bf3cc6dd95a2ccaaf61e9409faad8035efb9a2922aa6f1773244cfa9d1d14b7d`.

Types: `OneTip` (class, line 19)

- L27: `public OneTip(Alliance a)`
- L32: `public void initialize()`
- L40: `public void initializeLoop()`
- L47: `public void onStart()`
- L53: `private void holdRpm()`
- L58: `public void execute()`
- L63: `public void end()`
- L71: `private Command routine()`
- L80: `private Command shootCycle()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/paths/OneTipPaths.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/OpModeStorage.java`

### auto/blue/blue1tip.java

Alliance-specific autonomous registration wrapper.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/blue/blue1tip.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/blue/blue1tip.java); 13 lines; SHA-256 `3c54b2ceff69dff045b1cf6ce5474cafc88b0cedd0bc13a179c489845e628080`.

Types: `blue1tip` (class, line 9)

- L10: `public blue1tip()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/OneTip.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### auto/blue/blueClose.java

Alliance-specific autonomous registration wrapper.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/blue/blueClose.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/blue/blueClose.java); 13 lines; SHA-256 `740d69129f0313df7955deb8b7903a1349e87fa7129cb8b718d39dd82f8c9d93`.

Types: `blueClose` (class, line 9)

- L10: `public blueClose()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/Close.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### auto/paths/ClosePaths.java

Near-side paths, heading interpolation, mirrored poses and flower pose callback.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/paths/ClosePaths.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/paths/ClosePaths.java); 157 lines; SHA-256 `dec0445e831cef41de88636cf099b040ee3111143525bd74ff68c12d72ef36de`.

Types: `ClosePaths` (class, line 14), `Poses` (class, line 109)

- L15: `private ClosePaths()`
- L19: `public static PoseFactory poses(Alliance a)`
- L24: `public static Pose startPose(Alliance a)`
- L28: `public static Path preload(Alliance a)`
- L33: `public static Path prepLoading(Alliance a)`
- L38: `public static Path intakeLoading(Alliance a)`
- L46: `public static Path goNearFlower(Alliance a, Command openFlower)`
- L57: `public static Path approachFlower(Alliance a)`
- L62: `public static Path finishFlower(Alliance a)`
- L67: `public static Path moveBackForShooting(Alliance a)`
- L72: `public static Path park(Alliance a)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### auto/paths/OneTipPaths.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/paths/OneTipPaths.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/paths/OneTipPaths.java); 60 lines; SHA-256 `fb339ea3e6f2dd3366fd26f1ce84ca057a8b5c3e1046cced5eaadfc0b2f328dd`.

Types: `OneTipPaths` (class, line 11), `Poses` (class, line 45)

- L12: `private OneTipPaths()`
- L19: `public static PoseFactory poses(Alliance a)`
- L25: `private static Pose of(Alliance a, double x, double y, double headingDeg)`
- L30: `public static Pose startPose(Alliance a)`
- L34: `public static Path path1(Alliance a)`
- L39: `public static Path path2(Alliance a)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### auto/red/red1tip.java

Alliance-specific autonomous registration wrapper.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/red/red1tip.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/red/red1tip.java); 13 lines; SHA-256 `efbcff506bde42a9d86e375b9ab891c664a3735412b8451a4f3bd8f01e428670`.

Types: `red1tip` (class, line 9)

- L10: `public red1tip()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/OneTip.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### auto/red/redClose.java

Alliance-specific autonomous registration wrapper.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/red/redClose.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/red/redClose.java); 13 lines; SHA-256 `489f1823321533c36319bd4766448fb70337474b62b4ae21f6efc2a12b3d20ab`.

Types: `redClose` (class, line 9)

- L10: `public redClose()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/Close.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### pedro/Constants.java

Builds PulseFollower from Pinpoint localization, Mecanum or NoDrivetrain, and Foresight configuration.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java); 103 lines; SHA-256 `4eb6f261158a5cf1a904f899498037961650af89b2d74579a406fabe929ec670`.

Types: `Constants` (class, line 25)

- L87: `public static PulseFollower create(HardwareMap h)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/NoDrivetrain.java`

### pedro/NoDrivetrain.java

Drivetrain fallback when the four drive motors are absent.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/NoDrivetrain.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/NoDrivetrain.java); 16 lines; SHA-256 `4e98c00b715b2fa89c0dc41923a448b916fe7e481212c2a03f5cea64f9ea0bd9`.

Types: `NoDrivetrain` (class, line 9)

- L10: `public void drive(DrivePowers powers, boolean useBrake)`
- L11: `public double maxScaling(DrivePowers a, DrivePowers b)`
- L12: `public void stop()`
- L13: `public void stop(boolean useBrake)`
- L15: `public double interpolateVelocity(double a, double b, double c)`

Internal dependency candidates: none detected

### pedro/Tuning.java

Registers AutoTune procedures: Mecanum, Pinpoint, Foresight and Tests.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Tuning.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Tuning.java); 42 lines; SHA-256 `7c61f05fc65a658ff6347e176d45b5fb2f75496d9570357bc50bfaf97124db61`.

Types: `Tuning` (class, line 17)

- L19: `public static Procedure mecanumTuner()`
- L24: `public static Procedure pinpointTuner()`
- L29: `public static Procedure foresightTuner()`
- L36: `public static Procedure tests()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/ForesightTuner.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/MecanumTuner.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/PinpointTuner.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/Tests.java`

### pedro/procedures/ForesightTuner.java

AutoTune procedure: ForesightTuner.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/ForesightTuner.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/ForesightTuner.java); 1253 lines; SHA-256 `ed707ce17eb7eab9a331b58a1c7601ca800c6b112cac92d39ce3f96d9a80c0ca`.

Types: `ForesightTuner` (class, line 22), `ForwardVelocity` (class, line 125), `StrafeVelocity` (class, line 183), `ForwardDeceleration` (class, line 241), `StrafeDeceleration` (class, line 332), `HeadingBraking` (class, line 423), `State` (enum, line 540), `HeadingTuner` (class, line 568), `ForwardBraking` (class, line 681), `State` (enum, line 830), `StrafeBraking` (class, line 849), `State` (enum, line 998), `ForwardTranslational` (class, line 1017), `StrafeTranslational` (class, line 1137)

- L26: `public ForesightTuner(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction)`
- L33: `public void run() throws InterruptedException`
- L132: `public ForwardVelocity(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction, double distance)`
- L140: `protected Double runTuningOpMode() throws InterruptedException`
- L190: `public StrafeVelocity(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction, double distance)`
- L198: `protected Double runTuningOpMode() throws InterruptedException`
- L252: `public ForwardDeceleration(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction, double velocity)`
- L261: `protected Double runTuningOpMode() throws InterruptedException`
- L343: `public StrafeDeceleration(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction, double velocity)`
- L352: `protected Double runTuningOpMode() throws InterruptedException`
- L450: `public HeadingBraking(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction)`
- L458: `protected List<Double> runTuningOpMode() throws InterruptedException`
- L546: `private static double[] biasedGradient( int count, double max, double min, double bias )`
- L588: `public HeadingTuner(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction)`
- L595: `protected Double runTuningOpMode() throws InterruptedException`
- L644: `private double calculatekP(double alpha)`
- L650: `private void systemIdentification()`
- L707: `public ForwardBraking(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction, double headingLinear, double headingQuadratic, double headingKP, double distance)`
- L719: `protected List<Double> runTuningOpMode() throws InterruptedException`
- L785: `private double getHeadingPower(Localizer localizer)`
- L795: `private void drive(Drivetrain drivetrain, Localizer localizer)`
- L799: `private void brake(Drivetrain drivetrain, Localizer localizer)`
- L813: `private void collectTrialData(Localizer localizer, Drivetrain drivetrain)`
- L837: `private static double[] biasedGradient(int count, double max, double min, double bias)`
- L875: `public StrafeBraking(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction, double headingLinear, double headingQuadratic, double headingKP, double distance)`
- L887: `protected List<Double> runTuningOpMode() throws InterruptedException`
- L954: `private double getHeadingPower(Localizer localizer)`
- L963: `private void drive(Drivetrain drivetrain, Localizer localizer)`
- L967: `private void brake(Drivetrain drivetrain, Localizer localizer)`
- L981: `private void collectTrialData(Localizer localizer, Drivetrain drivetrain)`
- L1005: `private static double[] biasedGradient(int count, double max, double min, double bias)`
- L1039: `public ForwardTranslational(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction)`
- L1046: `protected List<Double> runTuningOpMode() throws InterruptedException`
- L1100: `private double calculatekP(double alpha)`
- L1106: `private void systemIdentification()`
- L1157: `public StrafeTranslational(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction)`
- L1164: `protected List<Double> runTuningOpMode() throws InterruptedException`
- L1217: `private double calculatekP(double alpha)`
- L1223: `private void systemIdentification()`

Internal dependency candidates: none detected

### pedro/procedures/MecanumTuner.java

AutoTune procedure: MecanumTuner.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/MecanumTuner.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/MecanumTuner.java); 96 lines; SHA-256 `78626e97be611a2190552370c5b4a1e393e38ff9831cdd206b428137020830c3`.

Types: `Direction` (enum, line 7), `MecanumTuner` (class, line 12), `SpinMotor` (class, line 77)

- L13: `public MecanumTuner()`
- L18: `public void run() throws InterruptedException`
- L54: `private Direction testMotor(Wheel wheel, String displayName, String hardwareName) throws InterruptedException`
- L80: `public SpinMotor(String displayName, String hardwareName)`
- L87: `protected Void runTuningOpMode()`

Internal dependency candidates: none detected

### pedro/procedures/OTOSTuner.java

AutoTune procedure: OTOSTuner.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/OTOSTuner.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/OTOSTuner.java); 210 lines; SHA-256 `3c8898501af8e1fbea6b9f6169a8f0e666dc8fe67a3ffc41fb9220fda1c80572`.

Types: `OTOSTuner` (class, line 15), `OTOSLinearScalar` (class, line 69), `OTOSAngularScalar` (class, line 113), `OTOSOffsets` (class, line 166)

- L16: `public OTOSTuner()`
- L21: `public void run() throws InterruptedException`
- L73: `public OTOSLinearScalar(String name, double distance)`
- L83: `protected Double runTuningOpMode()`
- L118: `public OTOSAngularScalar(String name, int turns)`
- L129: `protected Double runTuningOpMode()`
- L170: `public OTOSOffsets(String name, double linearScalar, double angularScalar)`
- L181: `protected List<Double> runTuningOpMode()`

Internal dependency candidates: none detected

### pedro/procedures/OctoQuadTuner.java

AutoTune procedure: OctoQuadTuner.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/OctoQuadTuner.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/OctoQuadTuner.java); 350 lines; SHA-256 `be98632e9388a766188b4eb54d025b55e006ea8fd7e186e36683a2fd4183a2e9`.

Types: `OctoQuadTuner` (class, line 16), `PodType` (enum, line 17), `OctoQuadHeadingScalar` (class, line 91), `OctoQuadCustomPodScalar` (class, line 140), `OctoQuadForwardDirection` (class, line 188), `OctoQuadStrafeDirection` (class, line 237), `OctoQuadOffsets` (class, line 287)

- L26: `public OctoQuadTuner()`
- L31: `public void run() throws InterruptedException`
- L99: `public OctoQuadHeadingScalar(String name, int turns, int xPodPort, int yPodPort)`
- L111: `protected Double runTuningOpMode() throws InterruptedException`
- L145: `public OctoQuadCustomPodScalar(Double distance, String name, int xPodPort, int yPodPort)`
- L157: `protected Double runTuningOpMode()`
- L195: `public OctoQuadForwardDirection(String name, OctoQuadTuner.PodType podType, double customPodScalar, double headingScalar, int xPodPort, int yPodPort)`
- L210: `protected Boolean runTuningOpMode()`
- L244: `public OctoQuadStrafeDirection(String name, OctoQuadTuner.PodType podType, double customPodScalar, double headingScalar, int xPodPort, int yPodPort)`
- L259: `protected Boolean runTuningOpMode()`
- L296: `public OctoQuadOffsets(String name, OctoQuadTuner.PodType podType, double customPodScalar, Boolean forwardPodReversed, Boolean strafePodReversed, double headingScalar, int xPodPort, int yPodPort)`
- L313: `protected List<Double> runTuningOpMode()`

Internal dependency candidates: none detected

### pedro/procedures/PinpointTuner.java

AutoTune procedure: PinpointTuner.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/PinpointTuner.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/PinpointTuner.java); 268 lines; SHA-256 `ffffcc842c736f1d18879cbde2e12824eb463bf93ac6f405322e09e7be1bf157`.

Types: `PinpointTuner` (class, line 14), `PodType` (enum, line 15), `PinpointCustomPodScalar` (class, line 72), `PinpointForwardDirection` (class, line 109), `PinpointStrafeDirection` (class, line 154), `PinpointOffsets` (class, line 198)

- L20: `public PinpointTuner()`
- L25: `public void run() throws InterruptedException`
- L77: `public PinpointCustomPodScalar(Double distance, String name)`
- L87: `protected Double runTuningOpMode() throws InterruptedException`
- L114: `public PinpointForwardDirection(String name, PinpointTuner.PodType podType, OptionalDouble customPodScalar)`
- L125: `protected Boolean runTuningOpMode() throws InterruptedException`
- L159: `public PinpointStrafeDirection(String name, PinpointTuner.PodType podType, OptionalDouble customPodScalar)`
- L170: `protected Boolean runTuningOpMode() throws InterruptedException`
- L205: `public PinpointOffsets(String name, PinpointTuner.PodType podType, OptionalDouble customPodScalar, Boolean forwardPodReversed, Boolean strafePodReversed)`
- L220: `protected List<Double> runTuningOpMode() throws InterruptedException`

Internal dependency candidates: none detected

### pedro/procedures/Tests.java

AutoTune procedure: Tests.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/Tests.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/Tests.java); 485 lines; SHA-256 `1da8c76374932336672833f84b526e1d104d0974deffb075f47e33ad6fbfd0be`.

Types: `Tests` (class, line 25), `Test` (enum, line 26), `TestsHold` (class, line 132), `TestsLine` (class, line 156), `TestsCurve` (class, line 198), `TestsInterpolation` (class, line 240), `TestsLocalization` (class, line 282), `TestsOdometry` (class, line 313), `Test` (enum, line 317), `TestsDriving` (class, line 442), `TestsPose` (class, line 461)

- L49: `public Tests(Function<HardwareMap, Drivetrain> drivetrainFunction, Function<HardwareMap, Localizer> localizerFunction, Supplier<Algorithm> algorithmSupplier)`
- L57: `public void run() throws InterruptedException`
- L135: `public TestsHold(Function<HardwareMap, Follower> followerFunction)`
- L141: `public Boolean runTuningOpMode() throws InterruptedException`
- L160: `public TestsLine(Function<HardwareMap, Follower> followerFunction, double distance)`
- L167: `public Boolean runTuningOpMode() throws InterruptedException`
- L202: `public TestsCurve(Function<HardwareMap, Follower> followerFunction, double distance)`
- L209: `public Boolean runTuningOpMode() throws InterruptedException`
- L244: `public TestsInterpolation(Function<HardwareMap, Follower> followerFunction, double distance)`
- L251: `public Boolean runTuningOpMode() throws InterruptedException`
- L286: `public TestsLocalization(Function<HardwareMap, Drivetrain> drivetrainFunction, Function<HardwareMap, Localizer> localizerFunction)`
- L293: `public Boolean runTuningOpMode() throws InterruptedException`
- L336: `public TestsOdometry(Function<HardwareMap, Drivetrain> drivetrainFunction, Function<HardwareMap, Localizer> localizerFunction)`
- L343: `public Boolean runTuningOpMode() throws InterruptedException`
- L445: `public TestsDriving(Function<HardwareMap, Drivetrain> drivetrainFunction)`
- L451: `public Boolean runTuningOpMode() throws InterruptedException`
- L464: `public TestsPose(Function<HardwareMap, Localizer> localizerFunction)`
- L470: `public Boolean runTuningOpMode() throws InterruptedException`

Internal dependency candidates: none detected

### pedro/procedures/ThreeWheelIMUTuner.java

AutoTune procedure: ThreeWheelIMUTuner.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/ThreeWheelIMUTuner.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/ThreeWheelIMUTuner.java); 328 lines; SHA-256 `f807403dbb40b5c591ea90df056ee916712c68facfc044aab5da3b44bd8aace8`.

Types: `ThreeWheelIMUTuner` (class, line 20), `ThreeWheelIMUResolution` (class, line 202), `ThreeWheelIMUOffsets` (class, line 240), `ThreeWheelIMUTurn` (class, line 290)

- L31: `public ThreeWheelIMUTuner()`
- L36: `public void run() throws InterruptedException`
- L155: `private List<Double> measure(String pod, double distance) throws InterruptedException`
- L216: `protected List<Double> runTuningOpMode()`
- L263: `protected List<Double> runTuningOpMode()`
- L302: `protected Double runTuningOpMode()`

Internal dependency candidates: none detected

### pedro/procedures/ThreeWheelTuner.java

AutoTune procedure: ThreeWheelTuner.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/ThreeWheelTuner.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/ThreeWheelTuner.java); 290 lines; SHA-256 `06d2a249a98213a5d1a62e0e438fc342d5f504815cdd2e93a1f6265c5c0118d6`.

Types: `ThreeWheelTuner` (class, line 18), `ThreeWheelResolution` (class, line 176), `ThreeWheelOffsets` (class, line 214), `ThreeWheelTurn` (class, line 258)

- L24: `public ThreeWheelTuner()`
- L29: `public void run() throws InterruptedException`
- L130: `private List<Double> measure(String pod, double distance) throws InterruptedException`
- L190: `protected List<Double> runTuningOpMode()`
- L237: `protected List<Double> runTuningOpMode()`
- L270: `protected Double runTuningOpMode()`

Internal dependency candidates: none detected

### pedro/procedures/TwoWheelTuner.java

AutoTune procedure: TwoWheelTuner.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/TwoWheelTuner.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/TwoWheelTuner.java); 404 lines; SHA-256 `67d107243b66bfdd5cf37ca80c8978fa67e9c4173f74ff9a5f458d9141de1383`.

Types: `TwoWheelTuner` (class, line 15), `TwoWheelSetup` (class, line 141), `TwoWheelForwardResolution` (class, line 164), `TwoWheelStrafeResolution` (class, line 211), `TwoWheelForwardDirection` (class, line 255), `TwoWheelStrafeDirection` (class, line 297), `TwoWheelOffsets` (class, line 339)

- L17: `public TwoWheelTuner()`
- L22: `public void run() throws InterruptedException`
- L180: `protected Double runTuningOpMode()`
- L227: `protected Double runTuningOpMode()`
- L274: `protected Boolean runTuningOpMode()`
- L316: `protected Boolean runTuningOpMode()`
- L369: `protected List<Double> runTuningOpMode()`

Internal dependency candidates: none detected

### subsystem/Drivetrain.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Drivetrain.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Drivetrain.java); 246 lines; SHA-256 `c8b1c1d5a0a94c1709c815917692d84e244f36d98284ee450a1d796a349cf147`.

Types: `Drivetrain` (class, line 21)

- L47: `public Drivetrain(HardwareMap hardwareMap, PulseFollower follower, Alliance alliance)`
- L56: `public void startTeleOpDrive()`
- L60: `public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior)`
- L68: `public void setPowers(double lf, double lr, double rf, double rr)`
- L96: `public void arcadeDrive(double x, double y, double rx, float DZ, float angleZero, float maxPower)`
- L179: `public double commandForward()`
- L181: `public double commandLeft()`
- L183: `public double commandTurn()`
- L185: `public double wheelPower(int wheel)`
- L194: `public void setFieldCentric(boolean fieldCentric)`
- L198: `public boolean isFieldCentric()`
- L202: `private double forwardOffsetDeg()`
- L206: `private Vector2D smoothGamepadAngle(double x, double y, double zeroAngle)`
- L218: `public void arcadeDrive(double x, double y, double rx)`
- L222: `public void arcadeDrive(Gamepad gamepad)`
- L226: `public double getLambda(double s, double alpha)`
- L237: `public void addTelemetry(Telemetry telemetry)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/RotMatrix.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/VectorMagnitude.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/VectorPrint.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/VectorTransform.java`

### subsystem/Flower.java

Optional flower mechanism servo.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Flower.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Flower.java); 35 lines; SHA-256 `fbb52a717745f277dfc9338d429821e134c1de0566ab4397825edf1eb75fa357`.

Types: `Flower` (class, line 10)

- L17: `public Flower(HardwareMap hw)`
- L21: `public void setDown(boolean state)`
- L26: `public void update()`
- L28: `public void stop()`
- L30: `public void toggle()`
- L32: `public boolean isDown()`
- L34: `public boolean isConnected()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`

### subsystem/Hood.java

Hood servo position and launch-angle control.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Hood.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Hood.java); 54 lines; SHA-256 `2318abe907bdad5d7a103c65f97a6b4710c15d41af36810677786e9fa3e9cbec`.

Types: `Hood` (class, line 13)

- L30: `public Hood(HardwareMap hw)`
- L40: `public void setLaunchAngle(double launchDeg)`
- L44: `public void setPosition(double position)`
- L53: `public double position()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java`

### subsystem/Intake.java

Intake plus optional belted transfer motor, controlled together.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Intake.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Intake.java); 89 lines; SHA-256 `b574e0f4433e1833996f0d17b988b6052bed2fc8fa3422ea426e5e72176c97d8`.

Types: `Intake` (class, line 13), `IntakeState` (enum, line 24)

- L36: `public Intake(HardwareMap hw)`
- L47: `private void setPower(double power)`
- L52: `public void on()`
- L58: `public void shoot()`
- L63: `public void reverse()`
- L68: `public void slowReverse()`
- L73: `public void off()`
- L78: `public IntakeState getState()`
- L82: `public boolean atState(IntakeState state)`
- L86: `public boolean hasTransferMotor()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/hardware/CachedMotor.java`

### subsystem/Latch.java

Optional shooting gate servo.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Latch.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Latch.java); 37 lines; SHA-256 `eebfe5b5b9cf813600d4db6f0a89e602c33f3b4ea4f733a2fa3bebed2fed7a07`.

Types: `Latch` (class, line 10)

- L17: `public Latch(HardwareMap hw)`
- L23: `public void open()`
- L29: `public void close()`
- L35: `public boolean isOpen()`
- L36: `public boolean isConnected()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`

### subsystem/Shooter.java

Dual flywheel motors, encoder feedback, PIDF and optional shooting bang-bang control.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Shooter.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Shooter.java); 169 lines; SHA-256 `d2b434d6cc55241f9c9d98fe63f2271fedfd52dcd3be779eba391f124788915c`.

Types: `Shooter` (class, line 19), `Mode` (enum, line 51)

- L70: `public Shooter(HardwareMap hw)`
- L82: `public void update()`
- L118: `private void writePower(double p)`
- L132: `private void readVoltage()`
- L140: `public void setTargetVelocity(double ticksPerSecond)`
- L141: `public void setTargetRpm(double motorRpm)`
- L143: `public void setShooting(boolean shooting)`
- L145: `public void setPowerFloor(boolean on)`
- L146: `public void partyMode()`
- L147: `public void stop()`
- L154: `public boolean isSpinning()`
- L155: `public boolean atTarget()`
- L156: `public double velocity()`
- L157: `public double targetVelocity()`
- L158: `public double rpm()`
- L159: `public double targetRpm()`
- L160: `public double power()`
- L162: `public double voltage()`
- L164: `public double rawVoltage()`
- L166: `public boolean voltageLost()`
- L167: `public Mode mode()`
- L168: `public boolean isShooting()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/control/PIDController.java`

### subsystem/Turret.java

Turret servo hardware, optional four-servo operation and robot-to-turret geometry.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Turret.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Turret.java); 202 lines; SHA-256 `165c9b8957cd12e2a902f04e785f582a8ac524bb670a28c168a42f8f459846a8`.

Types: `Turret` (class, line 18)

- L33: `public Turret(HardwareMap hw)`
- L46: `private static Servo.Direction direction(boolean reversed)`
- L50: `private boolean applyDirection(ServoImplEx servo, int i, boolean reversed)`
- L57: `public static Pose getTurretPose(Pose robotPose)`
- L68: `public static Vector2D getTurretToGoalVector(Pose turretPose, Pose goal)`
- L74: `public boolean isConnected()`
- L77: `public boolean hasFeedback()`
- L82: `public double feedbackVolts()`
- L85: `public double lastPosition()`
- L86: `public List<String> missing()`
- L88: `public void setPosition(double pos)`
- L116: `public Turret(HardwareMap hw, boolean fourServos)`
- L132: `private ServoImplEx extraServo(HardwareMap hw, String name, boolean reversed)`
- L145: `public int servoCount()`
- L164: `public void setPositionAll(double pos)`
- L185: `public void setExtraServosEnabled(boolean enabled)`
- L191: `private void setEnabled(ServoImplEx servo, boolean enabled)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`

### subsystem/aim/drive/DriveModel.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/drive/DriveModel.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/drive/DriveModel.java); 396 lines; SHA-256 `58a429158f7cfc8209550b4422ede52892a3b3579cc19338c114dd13e724cc8d`.

Types: `DriveModel` (class, line 29)

- L120: `public void setCommand(double forward, double left, double turn, boolean fieldCentric)`
- L130: `public void clearCommand()`
- L135: `public boolean hasCommand()`
- L146: `public void predict(double heading, double vx, double vy, double omega, double leadSec)`
- L151: `private void simulate(double heading, double vx, double vy, double omega, double leadSec)`
- L170: `public double predictForShot(double heading, double vx, double vy, double omega, double leadSec, double slowTo, double gateLookSec, double brakeStick)`
- L197: `private double slowAfter(double heading, double vx, double vy, double omega, double stick, double slowTo)`
- L215: `private boolean begin(double heading, double vx, double vy, double omega, double stick)`
- L247: `private void advance(double sec)`
- L254: `private void step(double dt)`
- L292: `private void finish(double heading)`
- L306: `public void track(double dtSec, double heading, double vx, double vy, double omega)`
- L373: `public boolean steady(double slack)`
- L378: `public boolean notResponding()`
- L380: `public boolean braking()`
- L382: `public double steadySec()`
- L384: `public double speedChange()`
- L387: `public double vx()`
- L388: `public double vy()`
- L390: `public double speed()`
- L392: `public double dx()`
- L393: `public double dy()`
- L395: `public double dHeading()`

Internal dependency candidates: none detected

### subsystem/aim/shot/Braking.java

Stopping prediction used by aiming.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/Braking.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/Braking.java); 88 lines; SHA-256 `49fb386f0041d510dc6de74c2090ea07755eac87b100fcde8c17a9ba1cdecebe`.

Types: `Braking` (class, line 6)

- L18: `public static double lambertW(double x)`
- L37: `private static double computeX(double t)`
- L42: `private static void refreshFactors()`
- L60: `private static void ensureFresh()`
- L68: `public static double speedAfter(double currentSpeed)`
- L76: `public static double distanceAfter(double currentSpeed)`
- L84: `public static double impliedDecel(double currentSpeed)`

Internal dependency candidates: none detected

### subsystem/aim/shot/ShooterCalc.java

Selects and solves shots; tuned-point/map lookup, motion prediction and hardware target conversion.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java); 527 lines; SHA-256 `9b4eb8a7224aadd3d79d817d0af172039ff4fc40570bbf221dbb4585ab6a3889`.

Types: `ShooterCalc` (class, line 18)

- L68: `private static void queryTuned(double range, double bearing)`
- L90: `public static double flightTime(double range, double hoodPosition)`
- L99: `public static void resetProjectionFilter()`
- L137: `public static double ballSpeedForMotorRpm(double motorRpm)`
- L196: `private static double hoodLaunchDeg(double position)`
- L203: `public static double launchMinDeg()`
- L206: `public static double launchMaxDeg()`
- L211: `public static double hoodServoPosition(double launchDeg)`
- L217: `public static double launchDegForHoodPosition(double position)`
- L222: `public static double hoodDegFromVertical(double launchDeg)`
- L226: `public static double normalizeDegrees(double degrees)`
- L234: `public static Pose goal(Alliance alliance, double robotY)`
- L258: `public static boolean hiveAimFar()`
- L280: `public static void setRpmSpeedCap(double inPerSec)`
- L282: `public static boolean rpmCapped()`
- L284: `private static double[] solveMeta(double robotHeading, double x, double goalTheta, Vector2D robotVel)`
- L355: `public static double[] solve( double robotHeading, Vector2D robotToGoalVector, Vector2D robotVel, double robotAngularVelocity)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/Braking.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterConstants.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/HiveCell.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/TunedShotTable.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### subsystem/aim/shot/ShooterConstants.java

Field/HIVE geometry, target selection constants and under-HIVE behavior.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterConstants.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterConstants.java); 56 lines; SHA-256 `fc230eb564588091665cf91cffa8535640c1fff35440034fdda4467866ba27e3`.

Types: `ShooterConstants` (class, line 7)

- L21: `public static Pose hiveAimPoint(boolean red, boolean far)`
- L30: `public static double hiveAimX(boolean red, boolean far)`
- L34: `public static double hiveAimY(boolean red, boolean far)`
- L49: `public static boolean underHive(double x, double y)`

Internal dependency candidates: none detected

### subsystem/aim/table/HiveCell.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/HiveCell.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/HiveCell.java); 11 lines; SHA-256 `3fce1a3147678e2f5f559cadb5ac273e2dc93489fedc4f9f75bee18ba3f91074`.

Types: `HiveCell` (enum, line 4)

- L7: `public static HiveCell of(boolean red, boolean far)`

Internal dependency candidates: none detected

### subsystem/aim/table/TunedShotPoints.java

Committed calibrated shot points.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/TunedShotPoints.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/TunedShotPoints.java); 166 lines; SHA-256 `659f4c70d823d5e05b429a5c71babe55555b047ea5166647aee1495f30238572`.

Types: `TunedShotPoints` (class, line 21)

- L22: `private TunedShotPoints()`
- L159: `private static TunedShotTable.Point p(HiveCell cell, double x, double y, double rpm, double hood)`
- L163: `private static TunedShotTable.Point p(HiveCell cell, double x, double y, double rpm, double hood, double flightSec)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/HiveCell.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/TunedShotTable.java`

### subsystem/aim/table/TunedShotTable.java

Blends hand-tuned points; merges committed points with Control Hub shotpoints.csv; mirrors between cells.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/TunedShotTable.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/TunedShotTable.java); 373 lines; SHA-256 `681b745130e37d2b1e818d1c45af19f1540cc26aba4cd95b977b0ff06c16e10b`.

Types: `TunedShotTable` (class, line 52), `Point` (class, line 83), `Shot` (class, line 119)

- L91: `public Point(HiveCell cell, double x, double y, double rpm, double hood, boolean fromFile)`
- L95: `public Point(HiveCell cell, double x, double y, double rpm, double hood, double flightSec, boolean fromFile)`
- L101: `public boolean hasFlightTime()`
- L104: `public String javaLine()`
- L137: `private TunedShotTable()`
- L140: `public static synchronized void load()`
- L174: `private static void rebuild()`
- L186: `private static void ensureLoaded()`
- L188: `public static File file()`
- L189: `public static String lastError()`
- L192: `private static HiveCell storedCell(HiveCell cell)`
- L201: `private static boolean isRed(HiveCell c)`
- L202: `private static boolean isFar(HiveCell c)`
- L206: `private static double storedX(HiveCell cell, double x)`
- L209: `private static double storedY(HiveCell cell, double y)`
- L221: `public static synchronized boolean lookup(HiveCell cell, double x, double y, Shot out)`
- L275: `private static double flightRatio(Point p)`
- L286: `public static synchronized Point save(HiveCell cell, double x, double y, double rpm, double hood) throws IOException`
- L293: `public static synchronized Point save(HiveCell cell, double x, double y, double rpm, double hood, double flightSec) throws IOException`
- L311: `public static synchronized Point nearest(HiveCell cell, double x, double y)`
- L327: `public static double distance(HiveCell cell, double x, double y, Point p)`
- L332: `public static synchronized boolean delete(Point p) throws IOException`
- L340: `public static synchronized void clearFile() throws IOException`
- L347: `public static synchronized List<Point> filePoints()`
- L348: `public static synchronized int count(boolean fromFile)`
- L356: `public static synchronized List<String> printJava()`
- L364: `private static void writeFile() throws IOException`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterConstants.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/HiveCell.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/TunedShotPoints.java`

### subsystem/aim/turret/DelayLine.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/DelayLine.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/DelayLine.java); 61 lines; SHA-256 `583aaeb4aa88ad188ea5f50bc50f25ab2002688add9ac750170a33e54e974c65`.

Types: `DelayLine` (class, line 7)

- L11: `public DelayLine(int size)`
- L16: `public void clear()`
- L22: `public void add(double timeSec, double value)`
- L29: `private int index(int back)`
- L35: `public double at(double timeSec)`
- L53: `public double held(double timeSec)`

Internal dependency candidates: none detected

### subsystem/aim/turret/TurretCalc.java

Turret servo gearing, angular limits, slew, alliance offsets and yaw compensation.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretCalc.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretCalc.java); 380 lines; SHA-256 `48828c09af7cffffccf1e09af8c6b8f9201511de346dcb01eb1c49aeecd06105`.

Types: `TurretCalc` (class, line 11)

- L45: `public static void setBraking(boolean on)`
- L46: `public static boolean braking()`
- L68: `public static void setTeleOp(boolean on)`
- L69: `public static boolean teleOp()`
- L71: `public static boolean shaping()`
- L73: `private static double shapingDamping()`
- L75: `private static double shaperGapSec()`
- L80: `private static double shaperLateShare()`
- L86: `public static double shaperDelaySec()`
- L121: `public static double turretDegPerServoDeg()`
- L126: `public static double servoPositionFor(double turretDeg)`
- L156: `public static void reset()`
- L181: `public static double solve(double commandedAngleDeg, double robotAngularVelocityRadPerSec, Alliance alliance)`
- L187: `public static double solve(double commandedAngleDeg, double robotAngularVelocityRadPerSec, double offsetDeg)`
- L202: `public static double solveWithoutWrap(double commandedAngleDeg, double robotAngularVelocityRadPerSec, double offsetDeg)`
- L215: `private static double targetAngle(double commandedAngleDeg, double robotAngularVelocityRadPerSec, double offsetDeg)`
- L222: `public static double leadSec()`
- L229: `public static double commandDeg()`
- L232: `public static double modelDeg()`
- L235: `public static double realAimErrorDeg()`
- L238: `public static double swingDeg()`
- L242: `public static double pendingDeg()`
- L245: `public static double gateErrorDeg()`
- L247: `public static boolean outOfRange()`
- L249: `public static double aimErrorDeg()`
- L251: `private static double servoPosition(double targetDeg)`
- L275: `private static void trackRealTurret()`
- L292: `private static double normalizeDegrees(double degrees)`
- L296: `private static double getClosestValidTurretAngle(double relativeGoalDegrees)`
- L333: `private static double slewTurret(double target)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/DelayLine.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretModel.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### subsystem/aim/turret/TurretModel.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretModel.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretModel.java); 69 lines; SHA-256 `3e9117266d65285e0ef8aa676c65b63734c95eaf9f83a5e301c4113369bd2572`.

Types: `TurretModel` (class, line 15)

- L22: `public void reset()`
- L38: `public void update(double dtSec, double sentDeg, double delaySec, double freqHz, double damping)`
- L66: `public double angleDeg()`
- L68: `public double rateDegPerSec()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/DelayLine.java`

### tele/Tele.java

Two-driver controls, field-centric drive, shooting gates, manual presets and live trims.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tele/Tele.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tele/Tele.java); 199 lines; SHA-256 `7a148850a789faf9d4e9ca7a793a1a728df9a6056c27355eaa43b1a79e5f81b2`.

Types: `Tele` (class, line 17)

- L33: `public Tele(Alliance a)`
- L40: `public void initialize()`
- L72: `public void initializeLoop()`
- L83: `public void execute()`
- L96: `public void end()`
- L108: `private void driver1()`
- L138: `private void driver2(double dt)`
- L178: `private double turretOffset()`
- L179: `private void setTurretOffset(double deg)`
- L185: `private boolean usingSavedPose()`
- L187: `private Pose startPose()`
- L191: `private String notConnected()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/OpModeStorage.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/TeleTelemetry.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/FloatSupplier.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/GamepadEx.java`

### tele/teleBlue.java

Alliance-specific TeleOp registration wrapper.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tele/teleBlue.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tele/teleBlue.java); 12 lines; SHA-256 `b7ef3ea40433ee90ab896b9c08b31b2fcd7b88ab199039503721bb8e65d79737`.

Types: `teleBlue` (class, line 8)

- L9: `public teleBlue()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tele/Tele.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### tele/teleRed.java

Alliance-specific TeleOp registration wrapper.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tele/teleRed.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tele/teleRed.java); 12 lines; SHA-256 `b886d30d4179a5093320a24659c1668a4375e282de433682767b007a8722a6e4`.

Types: `teleRed` (class, line 8)

- L9: `public teleRed()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tele/Tele.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`

### test/FlowerTest.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/FlowerTest.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/FlowerTest.java); 65 lines; SHA-256 `23a1e29836820edefb4e2dae9699145829b9e4641815c1b0a151d2d7e611a28b`.

Types: `FlowerTest` (class, line 17)

- L28: `public void initialize()`
- L35: `public void initializeLoop()`
- L41: `public void execute()`
- L51: `private void moveTo(double target)`
- L57: `private void show()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Flower.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/GamepadEx.java`

### test/FlywheelPIDFTest.java

Bench OpMode for intake, flywheel PIDF and solver-driven hood targets.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/FlywheelPIDFTest.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/FlywheelPIDFTest.java); 177 lines; SHA-256 `85ac6e4a11d28ed291e7b8b141669404d2bc51d8e2dc16e0309abf0945ed8fc0`.

Types: `FlywheelPIDFTest` (class, line 42)

- L68: `public void initialize()`
- L90: `public void initializeLoop()`
- L100: `public void execute()`
- L124: `private boolean showProblem()`
- L131: `private void runShooter()`
- L162: `private void solveForPose()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Hood.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Intake.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Shooter.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Turret.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterConstants.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/GamepadEx.java`

### test/HoodServoPositionTuning.java

Hood calibration OpMode.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/HoodServoPositionTuning.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/HoodServoPositionTuning.java); 64 lines; SHA-256 `eba6e4527a883258b4b64bbf9e0db2d3a9747972a84b7aa06b9cc2fef5cf4638`.

Types: `HoodServoPositionTuning` (class, line 23)

- L30: `public void initialize()`
- L38: `public void initializeLoop()`
- L44: `public void execute()`
- L57: `private void show()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Hood.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/GamepadEx.java`

### test/LatchPositionTuning.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/LatchPositionTuning.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/LatchPositionTuning.java); 123 lines; SHA-256 `0d1c0bcce6a9d13ac43688a9d0c6a5c8a86bb820720d56ef0c6b9a94b65678f6`.

Types: `LatchPositionTuning` (class, line 32)

- L46: `public void initialize()`
- L54: `public void initializeLoop()`
- L60: `public void execute()`
- L85: `private void nudge(double step)`
- L90: `private void moveTo(double pos, String why)`
- L96: `private void save(boolean asOpen)`
- L107: `private static double clamp(double pos)`
- L111: `private void show()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Latch.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/GamepadEx.java`

### test/ShotPointTuner.java

Drive, tune, save and export calibrated shot points.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/ShotPointTuner.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/ShotPointTuner.java); 297 lines; SHA-256 `234782c0c4b6930d167ecde7e28ac945a3f4e5991b31ab343bf7fba56c363bde`.

Types: `ShotPointTuner` (class, line 55)

- L82: `public void initialize()`
- L97: `public void initializeLoop()`
- L110: `public void onStart()`
- L116: `public void execute()`
- L136: `private void aim()`
- L154: `private void handleButtons()`
- L206: `private void nudgeTurret(double degrees)`
- L211: `private void nudge(double rpm, double hood)`
- L217: `private void save()`
- L238: `private void deleteNearest()`
- L256: `private void showTelemetry()`
- L294: `public void end()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Turret.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterConstants.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/HiveCell.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/table/TunedShotTable.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tele/Tele.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/FollowerLocalization.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/TeleTelemetry.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/FloatSupplier.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/GamepadEx.java`

### test/TurretCenter.java

Turret centering OpMode.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/TurretCenter.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/TurretCenter.java); 44 lines; SHA-256 `868e014e037734dfa9513749cc4bca26d04c4375152b2c3696a34084faf7903b`.

Types: `TurretCenter` (class, line 15)

- L19: `public void initialize()`
- L25: `public void initializeLoop()`
- L30: `public void execute()`
- L34: `private void hold()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Turret.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`

### test/TurretFeedbackTest.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/TurretFeedbackTest.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/TurretFeedbackTest.java); 548 lines; SHA-256 `60ed0092b519c66cbaca7a76046377ae5da1f207037ba55718f6d1a28dcdc555`.

Types: `TurretFeedbackTest` (class, line 59), `Step` (class, line 95), `Script` (class, line 131)

- L143: `public Script()`
- L211: `private void move(int phase, double toDeg, double rate)`
- L218: `private void hold(int phase, double sec)`
- L223: `private void snap(double toDeg)`
- L229: `private void tele(double toDeg, boolean braking, boolean resetCalc, boolean teleOp)`
- L235: `public boolean done()`
- L237: `public Step step()`
- L238: `public int index()`
- L240: `public double stepSec()`
- L242: `public double cmdDeg()`
- L245: `public void abort()`
- L252: `private double teleCmdDeg()`
- L258: `public double update(double dt)`
- L311: `private static double clipDeg(double deg)`
- L315: `private static double clipServo(double pos)`
- L343: `public void runOpMode()`
- L461: `private void noteVolts(double volts)`
- L468: `private void showSummary()`
- L491: `private double readBattery()`
- L497: `private static double clipLow()`
- L498: `private static double clipHigh()`
- L501: `private File save()`
- L511: `public void run()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Turret.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretModel.java`

### test/TurretTest.java

Turret hardware test OpMode.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/TurretTest.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/TurretTest.java); 305 lines; SHA-256 `6d6c97bc1409e19a721ff50fc6251985970c451917282e93bada68548aa1d59d`.

Types: `TurretTest` (class, line 55), `Mode` (enum, line 70)

- L90: `public void initialize()`
- L122: `public void initializeLoop()`
- L132: `public void execute()`
- L174: `private boolean showNoServos()`
- L183: `private void commonControls()`
- L190: `private int activeServoCount()`
- L195: `private void setSingleServo(boolean single)`
- L201: `private void setTurret(double pos)`
- L227: `private void smoothTowardTarget(double dt)`
- L248: `private static double servoUnits(double turretDeg)`
- L252: `private void resetPose()`
- L258: `private void track()`
- L269: `private static double turretDegFor(double servoPos)`
- L274: `private void show()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Turret.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/GamepadEx.java`

### test/TurretTrackingTest.java

Checks turret tracking using localization.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/TurretTrackingTest.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/test/TurretTrackingTest.java); 168 lines; SHA-256 `effe5d429045b555672c08df4ad20fcd24536d7652744745d9b9dddce529e24d`.

Types: `TurretTrackingTest` (class, line 39), `Aim` (enum, line 43)

- L57: `public void initialize()`
- L81: `public void initializeLoop()`
- L92: `public void execute()`
- L105: `private boolean showProblem()`
- L112: `private void pickAlliance()`
- L117: `private void resetPose()`
- L122: `private Pose goal(Alliance a, double robotY)`
- L134: `private void track()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareNames.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/Turret.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterConstants.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/TeleTelemetry.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/GamepadEx.java`

### util/Alliance.java

Shared alliance selection.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java); 6 lines; SHA-256 `b58fbc8f05e4ab1fd99ae1eaf85e3c66b7229547faa5eba37fad118389920cca`.

Types: `Alliance` (enum, line 3)


Internal dependency candidates: none detected

### util/CommandOpMode.java

LinearOpMode lifecycle driving the Ivy scheduler; resets scheduler before final end().

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/CommandOpMode.java); 54 lines; SHA-256 `1ed9713cc408d1d61d14aeb738192b37072e45b2f829911f73f2bece099640d9`.

Types: `CommandOpMode` (class, line 7)

- L9: `public void runOpMode() throws InterruptedException`
- L35: `public void reset()`
- L39: `public void schedule(Command... commands)`
- L43: `public abstract void initialize()`
- L45: `public void initializeLoop()`
- L47: `public void execute()`
- L49: `public void onStart()`
- L51: `public void end()`
- L53: `public void preInit()`

Internal dependency candidates: none detected

### util/DriveLogger.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/DriveLogger.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/DriveLogger.java); 166 lines; SHA-256 `e68a5cddaaab1caf7d3f4087cfdb6e4de3691bc3841e20f5c8fd5680db2c860e`.

Types: `DriveLogger` (class, line 26)

- L89: `public double[] row()`
- L92: `public void commit()`
- L100: `public int rowCount()`
- L102: `public boolean full()`
- L108: `public File save()`
- L117: `public void run()`
- L130: `private static File newFile()`

Internal dependency candidates: none detected

### util/FollowerLocalization.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/FollowerLocalization.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/FollowerLocalization.java); 33 lines; SHA-256 `8cadecc6866b4f0181ec84415184be2e6c1acf417f555eb3dd0049e6f060ffcc`.

Types: `FollowerLocalization` (class, line 22)

- L23: `private FollowerLocalization()`
- L25: `public static void update(PulseFollower follower)`

Internal dependency candidates: none detected

### util/OpModeStorage.java

Pose handoff between OpModes.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/OpModeStorage.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/OpModeStorage.java); 9 lines; SHA-256 `cd4cf3ba0275a02eccc48c2037c2744a12e4728b0b106ae4aa28c5af9dbd500a`.

Types: `OpModeStorage` (class, line 5)

- L6: `private OpModeStorage()`

Internal dependency candidates: none detected

### util/ShotLogger.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/ShotLogger.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/ShotLogger.java); 155 lines; SHA-256 `ef46724fd2af38bcabd2d4cab3694a493bfb37e113c4ea7953833e17090c4887`.

Types: `ShotLogger` (class, line 24)

- L57: `public double[] row()`
- L60: `public void commit(boolean shooting)`
- L78: `private void flushRunUp(double now)`
- L86: `private void append(double[] from, int offset)`
- L93: `public int rowCount()`
- L99: `public File save()`
- L110: `public void run()`
- L123: `private static File newFile()`

Internal dependency candidates: none detected

### util/TeleTelemetry.java

Driver Station and Panels telemetry presentation.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/TeleTelemetry.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/TeleTelemetry.java); 122 lines; SHA-256 `d334b372506e0e0b353d7024ee2f3c6ced97cf59a0269b7ecab967cd21e44d9b`.

Types: `TeleTelemetry` (class, line 16)

- L22: `public TeleTelemetry(Telemetry telemetry, Robot robot, Alliance a)`
- L28: `public void update(double turretOffset)`
- L35: `public static String poseText(Pose pose)`
- L39: `public static String shotSourceText()`
- L45: `private String driver2Text(double turretOffset)`
- L54: `private void driverStation(double turretOffset)`
- L94: `private void panels(double turretOffset)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/shot/ShooterCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/aim/turret/TurretCalc.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/Alliance.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/DriveLogger.java`

### util/control/PIDController.java

Reusable PID feedback math.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/control/PIDController.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/control/PIDController.java); 86 lines; SHA-256 `fdab1d6e234984cabf4d464fc9ba911580513cc3b2f592b46e06769e8d6968e7`.

Types: `PIDController` (class, line 6)

- L12: `public PIDController(double p, double i, double d, double f, boolean velocityMode)`
- L22: `public void setDeadband(double deadband)`
- L26: `public double update(double target, double current)`
- L30: `public double update(double target, double current, double voltage)`
- L74: `public void reset()`
- L80: `public void setGains(double p, double i, double d, double f)`

Internal dependency candidates: none detected

### util/data/TriTuple.java

Three-value data container.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/data/TriTuple.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/data/TriTuple.java); 10 lines; SHA-256 `b296aa82d725f02df08ac3abd4f1bf943a0fdea3c52d720dcf647ec2ea810ca1`.

Types: `TriTuple` (class, line 3)

- L6: `public TriTuple(T1 val1, T2 val2, T3 val3)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/data/Tuple.java`

### util/data/Tuple.java

Two-value data container.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/data/Tuple.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/data/Tuple.java); 11 lines; SHA-256 `5ccd9012c0f3e23d94fe2ba0f48f263af50d05a0c2cff2af62b69187933ab313`.

Types: `Tuple` (class, line 3)

- L7: `public Tuple(T1 val1, T2 val2)`

Internal dependency candidates: none detected

### util/filter/Filter.java

Numeric filter contract.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/filter/Filter.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/filter/Filter.java); 8 lines; SHA-256 `9f02e877efc8ad0988ba26bf1de9893b0f7cfc1660903188bf85bbcc35fce8ea`.

Types: `Filter` (class, line 3)

- L4: `public abstract double update(double value)`
- L5: `public abstract double getValue()`
- L6: `public abstract double getRawValue()`
- L7: `public abstract void forceSet(double value)`

Internal dependency candidates: none detected

### util/filter/ScalingLowPassFilter.java

Scaling low-pass signal filtering.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/filter/ScalingLowPassFilter.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/filter/ScalingLowPassFilter.java); 89 lines; SHA-256 `460ba060439a436da81301c87318ac347ad0fb3b35366f71c623a31248f89ed4`.

Types: `ScalingLowPassFilter` (class, line 7)

- L15: `public ScalingLowPassFilter(double coeff, double factor, double scaleFactor)`
- L21: `public ScalingLowPassFilter(TriTuple<Double, Double, Double> values)`
- L25: `public ScalingLowPassFilter(double factor, double scaleFactor)`
- L29: `public ScalingLowPassFilter(double scaleFactor)`
- L33: `public void setValues(double coeff, double factor, double scaleFactor)`
- L39: `public void setValues(TriTuple<Double, Double, Double> values)`
- L43: `public void setCoefficient(double coeff)`
- L47: `public void setFactor(double factor)`
- L51: `public void setScaleFactor(double scaleFactor)`
- L55: `public double update(double value)`
- L76: `public double getValue()`
- L80: `public double getRawValue()`
- L85: `public void forceSet(double value)`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/data/TriTuple.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/filter/Filter.java`

### util/filter/StillFilter.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/filter/StillFilter.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/filter/StillFilter.java); 75 lines; SHA-256 `1872559d58cc77c2dfe5f8c2ae461afc8739b528ba31acd3f32e6abb2a2e6e4f`.

Types: `StillFilter` (class, line 19)

- L34: `public void update(double vx, double vy, double omegaRadPerSec)`
- L50: `public double vx()`
- L51: `public double vy()`
- L53: `public double omega()`
- L55: `public boolean still()`
- L58: `public double hold(double solvedDeg)`
- L70: `private static double fade(double value, double still, double full)`

Internal dependency candidates: none detected

### util/hardware/CachedMotor.java

Motor hardware wrapper with cached writes.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/hardware/CachedMotor.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/hardware/CachedMotor.java); 434 lines; SHA-256 `8ad84567181284e935bd99951041ac358d94c10910c2786bb561de16556e32d3`.

Types: `CachedMotor` (class, line 21)

- L49: `public CachedMotor(DcMotorEx motor)`
- L56: `public CachedMotor(HardwareMap hardwareMap, String name)`
- L64: `private void _init()`
- L77: `public void setOnlyQuickPower(boolean onlyQuickPower)`
- L82: `public void setMotorEnable()`
- L87: `public void setMotorDisable()`
- L92: `public boolean isMotorEnabled()`
- L97: `public void setVelocity(double angularRate)`
- L105: `public void setVelocity(double angularRate, AngleUnit unit)`
- L109: `public double getTargetVelocity()`
- L114: `public double getVelocity()`
- L120: `public double getVelocity(AngleUnit unit)`
- L126: `public void setPIDCoefficients(RunMode mode, PIDCoefficients pidCoefficients)`
- L132: `public void setPIDFCoefficients(RunMode mode, PIDFCoefficients pidfCoefficients) throws UnsupportedOperationException`
- L145: `public void setVelocityPIDFCoefficients(PIDFCoefficients pidfCoefficients)`
- L150: `public void setVelocityPIDFCoefficients(double p, double i, double d, double f)`
- L156: `public void setPositionPIDFCoefficients(double p)`
- L161: `public void setPositionPIDFCoefficients(PIDFCoefficients pidfCoefficients)`
- L165: `public void setPositionPIDFCoefficients(double p, double i, double d, double f)`
- L171: `public PIDCoefficients getPIDCoefficients(RunMode mode)`
- L177: `public PIDFCoefficients getPIDFCoefficients(RunMode mode)`
- L189: `public PIDFCoefficients getVelocityPIDFCoefficients()`
- L193: `public PIDFCoefficients getPositionPIDFCoefficients()`
- L198: `public void setTargetPositionTolerance(int tolerance)`
- L204: `public int getTargetPositionTolerance()`
- L208: `public void setCurrentCacheTime(int currentCacheTimeMS)`
- L212: `public void setCurrentFilter(double coeff, double factor, double scaleFactor)`
- L216: `public void setCurrentFilter(TriTuple<Double, Double, Double> values)`
- L221: `public double getCurrent(CurrentUnit unit)`
- L247: `public double getRawCurrent(CurrentUnit unit)`
- L274: `public double getCurrentAlert(CurrentUnit unit)`
- L279: `public void setCurrentAlert(double current, CurrentUnit unit)`
- L284: `public boolean isOverCurrent()`
- L289: `public MotorConfigurationType getMotorType()`
- L294: `public void setMotorType(MotorConfigurationType motorType)`
- L299: `public DcMotorController getController()`
- L304: `public int getPortNumber()`
- L309: `public void setZeroPowerBehavior(ZeroPowerBehavior zeroPowerBehavior)`
- L313: `public void setZeroPowerBehavior(ZeroPowerBehavior zeroPowerBehavior, boolean force)`
- L320: `public ZeroPowerBehavior getZeroPowerBehavior()`
- L326: `public void setPowerFloat()`
- L331: `public boolean getPowerFloat()`
- L336: `public void setTargetPosition(int position)`
- L343: `public int getTargetPosition()`
- L348: `public boolean isBusy()`
- L353: `public int getCurrentPosition()`
- L358: `public void setMode(RunMode mode)`
- L364: `public RunMode getMode()`
- L368: `public void resetEncoder()`
- L374: `public void setDirection(Direction direction)`
- L379: `public void setInverted(boolean inverted)`
- L384: `public Direction getDirection()`
- L388: `public boolean getInverted()`
- L393: `public void setPower(double power)`
- L401: `public double getPower()`
- L406: `public Manufacturer getManufacturer()`
- L411: `public String getDeviceName()`
- L416: `public String getConnectionInfo()`
- L421: `public int getVersion()`
- L426: `public void resetDeviceConfigurationForOpMode()`
- L431: `public void close()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/data/TriTuple.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/filter/ScalingLowPassFilter.java`

### util/input/BooleanSwitch.java

Boolean input state and edge tracking.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/BooleanSwitch.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/BooleanSwitch.java); 114 lines; SHA-256 `e8b9bc37d8302ea1a326074db6d310e703df65bcd1c2cc279ddfc282df2556e8`.

Types: `BooleanSwitch` (class, line 5)

- L14: `public BooleanSwitch(BooleanSupplier decider)`
- L18: `public void update()`
- L29: `public boolean isTrue()`
- L33: `public boolean isRisingEdge()`
- L37: `public boolean isFallingEdge()`
- L41: `public boolean isToggled()`
- L45: `public BooleanSwitch risingEdge()`
- L49: `public BooleanSwitch fallingEdge()`
- L53: `public BooleanSwitch toggled()`
- L57: `public BooleanSwitch and(BooleanSwitch other)`
- L64: `public BooleanSwitch and(BooleanSupplier other)`
- L68: `public BooleanSwitch or(BooleanSwitch other)`
- L75: `public BooleanSwitch or(BooleanSupplier other)`
- L79: `public BooleanSwitch not()`
- L83: `private boolean canPress(long timestamp, long interval)`
- L90: `public boolean canPress(long timeStamp)`
- L95: `public boolean canPressShort(long timeStamp)`
- L100: `public boolean canPress4Short(long timeStamp)`
- L105: `public boolean canPress6Short(long timeStamp)`
- L110: `public BooleanSwitch setUpdateFunction(Runnable r)`

Internal dependency candidates: none detected

### util/input/FloatSupplier.java

Analog input supplier and trigger helpers.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/FloatSupplier.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/FloatSupplier.java); 36 lines; SHA-256 `048b718ed9414e794e404e701cec33f1e9787f561f99a9f4be53a44e0a8d2dd8`.

Types: `FloatSupplier` (class, line 5)

- L9: `public FloatSupplier(Supplier<Float> floatSupplier)`
- L13: `public float getVal()`
- L17: `public void update()`
- L21: `public BooleanSwitch clamped(float thresholdMin, float thresholdMax)`
- L25: `public BooleanSwitch greaterThan(float thresholdMin)`
- L29: `public BooleanSwitch lessThan(float thresholdMax)`
- L33: `public BooleanSwitch isPress()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/BooleanSwitch.java`

### util/input/GamepadEx.java

Gamepad inputs with edge-aware buttons and suppliers.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/GamepadEx.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/GamepadEx.java); 134 lines; SHA-256 `0344c8b606de8c0f644dafffdf1f2c2b9af2215595a4bff1466df56da5e4638d`.

Types: `GamepadEx` (class, line 12)

- L48: `public GamepadEx(Gamepad gamepad)`
- L80: `public void apply(Function<BooleanSwitch, BooleanSwitch> function)`
- L84: `public void left_trigger_button(Function<FloatSupplier, BooleanSwitch> f)`
- L89: `public void right_trigger_button(Function<FloatSupplier, BooleanSwitch> f)`
- L94: `public void left_stick_x_button(Function<FloatSupplier, BooleanSwitch> f)`
- L99: `public void left_stick_y_button(Function<FloatSupplier, BooleanSwitch> f)`
- L104: `public void right_stick_x_button(Function<FloatSupplier, BooleanSwitch> f)`
- L109: `public void right_stick_y_button(Function<FloatSupplier, BooleanSwitch> f)`
- L114: `public Vector2D leftStick()`
- L118: `public Vector2D rightStick()`
- L122: `public void rumble(double ms)`
- L126: `public void addButton(BooleanSwitch button)`
- L130: `public void update()`

Internal dependency candidates: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/BooleanSwitch.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/input/FloatSupplier.java`

### util/math/RotMatrix.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/RotMatrix.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/RotMatrix.java); 25 lines; SHA-256 `7733f325ed07b7402633c00c8d05dc866bf6c093c23e11fd10b423136b895fc5`.

Types: `RotMatrix` (class, line 9)

- L10: `private RotMatrix()`
- L16: `public static Matrix rotMatrix(double angle)`

Internal dependency candidates: none detected

### util/math/VectorMagnitude.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/VectorMagnitude.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/VectorMagnitude.java); 19 lines; SHA-256 `e3ecd87cf55a2a49a8e39bd39168a9c048f1f8f7c7283fa2c1080732f65367c9`.

Types: `VectorMagnitude` (class, line 9)

- L10: `private VectorMagnitude()`
- L16: `public static double magnitude(Vector2D v)`

Internal dependency candidates: none detected

### util/math/VectorPrint.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/VectorPrint.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/VectorPrint.java); 12 lines; SHA-256 `040e82cb5c1cb3dc976368916362942ad21099fb40c6c28bf1958a037074f533`.

Types: `VectorPrint` (class, line 6)

- L7: `private VectorPrint()`
- L9: `public static String print(Vector2D v)`

Internal dependency candidates: none detected

### util/math/VectorTransform.java

Project support file.

Source: [TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/VectorTransform.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/math/VectorTransform.java); 34 lines; SHA-256 `f1bd720d0288808294fe71d5d3ff43d8a074fdce7e53d81131394583ddf8f7e6`.

Types: `VectorTransform` (class, line 10)

- L11: `private VectorTransform()`
- L19: `public static Vector2D transform(Vector2D v, Matrix matrix)`

Internal dependency candidates: none detected
