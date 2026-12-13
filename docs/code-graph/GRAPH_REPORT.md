# Graph Report - teamcode  (2026-12-12)

## Corpus Check
- 56 files · ~64,777 words
- Verdict: corpus is large enough that graph structure adds value.

## Summary
- 756 nodes · 1992 edges · 25 communities (19 shown, 6 thin omitted)
- Extraction: 90% EXTRACTED · 10% INFERRED · 0% AMBIGUOUS · INFERRED: 203 edges (avg confidence: 0.83)
- Token cost: 0 input · 0 output

## Community Hubs (Navigation)
- Shooter Tests And Tools
- Auto Routes (Pedro Paths)
- Field Localization And TeleOp
- Auto Shooting Flow
- Shot Physics And Flywheel
- Old TeleOp And Turret Tracking
- Pedro Auto Offsets
- Foresight Tuner
- Pinpoint Tuner
- Intake Sensor Tracker
- Auto OpMode Entry Points
- Drive Lock And Scaling
- Mecanum Tuner
- Tuner Offsets
- Old Main Auto
- Pedro Tuning Menu
- Shot Model Math
- Field Path Planner
- Foresight Tuner Steps
- Foresight Tuner Math
- Pedro Tests
- Foresight Helpers A
- Foresight Helpers B
- Foresight Helpers C
- Pedro Test Helpers

## God Nodes (most connected - your core abstractions)
1. `TrackingShooter` - 38 edges
2. `AutoShooter` - 27 edges
3. `CellShot` - 26 edges
4. `MainTeleOp` - 23 edges
5. `BlueTopGardenPaths` - 20 edges
6. `FieldLocalizer` - 20 edges
7. `GardenPaths` - 20 edges
8. `IntakeTracker` - 20 edges
9. `RedBottomGardenPaths` - 19 edges
10. `TurretShooterTest` - 17 edges

## Surprising Connections (you probably didn't know these)
- `TagTurretTracker` --references--> `AutoAngle`  [EXTRACTED]
  TagTurretTracker.java → AutoAngle.java
- `AutoShooter` --references--> `TrackingShooter`  [EXTRACTED]
  AutoShooter.java → TrackingShooter.java
- `BlueAuto` --inherits--> `MainAuto`  [EXTRACTED]
  BlueAuto.java → MainAuto.java
- `BlueBottomAuto` --inherits--> `ShootParkAuto`  [EXTRACTED]
  BlueBottomAuto.java → ShootParkAuto.java
- `BlueTopGardenAuto` --inherits--> `GardenAuto`  [EXTRACTED]
  BlueTopGardenAuto.java → GardenAuto.java

## Import Cycles
- None detected.

## Communities (25 total, 6 thin omitted)

### Community 0 - "Shooter Tests And Tools"
Cohesion: 0.05
Nodes (14): IntakeRPM, IntakeTrackerTest, MatchBlueTeleOp, MatchRedTeleOp, MecanumIntakeOuttake, PathTest, Constants, RpmTest (+6 more)

### Community 1 - "Auto Routes (Pedro Paths)"
Cohesion: 0.06
Nodes (6): BlueBottomPaths, BlueTopGardenPaths, GardenPaths, RedBottomGardenPaths, RedTopPaths, ShootParkPaths

### Community 2 - "Field Localization And TeleOp"
Cohesion: 0.07
Nodes (6): BiobuzzField, FieldLocalizer, Obs, MatchTeleOp, PoseHandoff, TrackingShooter

### Community 3 - "Auto Shooting Flow"
Cohesion: 0.06
Nodes (30): AutoShooter, GardenAuto, Step, BACK_AWAY, DONE, DWELL, INTO_CORNER, PARK (+22 more)

### Community 4 - "Shot Physics And Flywheel"
Cohesion: 0.07
Nodes (7): AutoAngle, AutoShot, Plan, CellShot, Window, FlywheelControl, TurretShooterTest

### Community 5 - "Old TeleOp And Turret Tracking"
Cohesion: 0.07
Nodes (8): BlueTeleOp, LimelightTrackingTest, Tag, MainTeleOp, RedTeleOp, RobotPose, TagTurretTracker, Tag

### Community 6 - "Pedro Auto Offsets"
Cohesion: 0.11
Nodes (9): Tests, TestsCurve, TestsDriving, TestsHold, TestsInterpolation, TestsLine, TestsLocalization, TestsOdometry (+1 more)

### Community 7 - "Foresight Tuner"
Cohesion: 0.17
Nodes (7): ForwardBraking, ForwardDeceleration, ForwardVelocity, MotionCheck, StrafeBraking, StrafeDeceleration, StrafeVelocity

### Community 8 - "Pinpoint Tuner"
Cohesion: 0.12
Nodes (11): AutoOffsets, Method, AUTOMATIC, MANUAL, PinpointForwardDirection, PinpointStrafeDirection, PinpointTuner, PodType (+3 more)

### Community 9 - "Intake Sensor Tracker"
Cohesion: 0.14
Nodes (6): IntakeTracker, Type, EMPTY, NECTAR, POLLEN, UNKNOWN

### Community 10 - "Auto OpMode Entry Points"
Cohesion: 0.11
Nodes (5): BlueAuto, BlueBottomAuto, BlueTopGardenAuto, RedBottomGardenAuto, RedTopAuto

### Community 11 - "Drive Lock And Scaling"
Cohesion: 0.13
Nodes (6): PositionLockController, State, COASTING, HOLDING, MANUAL, ScaledDrivetrain

### Community 12 - "Mecanum Tuner"
Cohesion: 0.15
Nodes (5): Direction, FORWARD, REVERSE, MecanumTuner, SpinMotor

### Community 14 - "Old Main Auto"
Cohesion: 0.16
Nodes (10): MainAuto, Step, DELAY, DONE, DRIVE_TO_PARK, DRIVE_TO_SHOOT, FEED, OPEN_GATE (+2 more)

### Community 19 - "Foresight Tuner Math"
Cohesion: 0.25
Nodes (5): HeadingBraking, State, BRAKE, DONE, DRIVE

### Community 20 - "Pedro Tests"
Cohesion: 0.22
Nodes (9): Test, CURVED, DRIVING, HOLD, INTERPOLATION_CURVED, LINE, LOCALIZATION, ODOMETRY (+1 more)

### Community 21 - "Foresight Helpers A"
Cohesion: 0.40
Nodes (5): State, BRAKE, DONE, DRIVE, WAIT

### Community 23 - "Foresight Helpers C"
Cohesion: 0.40
Nodes (5): State, BRAKE, DONE, DRIVE, WAIT

### Community 24 - "Pedro Test Helpers"
Cohesion: 0.40
Nodes (5): Test, FORWARD, IDLE, LEFT, TURN

## Knowledge Gaps
- **68 isolated node(s):** `TO_SPOT`, `SETTLE`, `SHOOT3`, `WATCH_TIP`, `SHOOT4` (+63 more)
  These have ≤1 connection - possible missing edges. (Counts symbols only; 126 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **6 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `TrackingShooter` connect `Field Localization And TeleOp` to `Shooter Tests And Tools`, `Auto Shooting Flow`, `Shot Physics And Flywheel`?**
  _High betweenness centrality (0.138) - this node is a cross-community bridge._
- **What connects `TO_SPOT`, `SETTLE`, `SHOOT3` to the rest of the system?**
  _68 weakly-connected nodes found - possible missing edges._
- **Should `Shooter Tests And Tools` be split into smaller, more focused modules?**
  _Cohesion score 0.05457875457875458 - nodes in this community are weakly interconnected._
- **Why does `IntakeTracker` connect `Intake Sensor Tracker` to `Shooter Tests And Tools`, `Auto Shooting Flow`?**
  _High betweenness centrality (0.054) - this node is a cross-community bridge._
- **Should `Auto Routes (Pedro Paths)` be split into smaller, more focused modules?**
  _Cohesion score 0.06390977443609022 - nodes in this community are weakly interconnected._
- **Why does `GardenAuto` connect `Auto Shooting Flow` to `Shooter Tests And Tools`, `Auto Routes (Pedro Paths)`, `Auto OpMode Entry Points`, `Pedro Auto Offsets`?**
  _High betweenness centrality (0.050) - this node is a cross-community bridge._
- **Should `Field Localization And TeleOp` be split into smaller, more focused modules?**
  _Cohesion score 0.06774774774774775 - nodes in this community are weakly interconnected._