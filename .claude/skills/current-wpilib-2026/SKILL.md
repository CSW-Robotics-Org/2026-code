---
# Copyright Unlabs, LLC — PolyForm Noncommercial 1.0.0. Commercial use: see COMMERCIAL-LICENSE.md
# Modified by FRC Team 5347 (2026-11-30): rewritten for WPILib 2026 from the 2027 original.
name: current-wpilib-2026
description: Use when generating, reviewing, or explaining WPILib 2026 robot code; load this skill before any answer names a WPILib package, class, or Gradle task. It records only the 2026 facts that were established from this project or from fetched WPILib documentation, and says which source each came from.
---

# current-wpilib-2026

**Last verified: 2026-11-30**

> **Port notice.** The Unlabs toolkit shipped this skill for WPILib **2027 alpha-7** (`org.wpilib`,
> Systemcore, JDK 25). Team 5347's robot project is on **WPILib 2026**, so this file was rewritten.
> The 2027 reference files were removed, not converted: they recorded 2027 measurements, and none of
> them is true of this project. **This port is much smaller than the original on purpose.** It lists
> only what could be established, and everything else goes through `frc-docs-checker` or the project's
> own code. Unlike the 2027 original, nothing here was measured by compiling against 2026 jars.

## What this host is for

Other commands cite this file for the package root, the command framework, and the task names. A
fact missing here is **not established**: say so, ask `frc-docs-checker`, or read the project.

## Owned facts

| Fact | Value | Source |
|---|---|---|
| Season / build | WPILib **2026**, GradleRIO `2026.2.1` | `build.gradle` plugin line |
| Newest 2026 release at verification | `2026.2.1`, marked "Latest" on the allwpilib releases page | fetched 2026-11-30, github.com/wpilibsuite/allwpilib/releases |
| Java package root | **`edu.wpi.first`** | every WPILib import in this project's `src` |
| Command framework | Commands v2, `edu.wpi.first.wpilibj2.command` | this project's `src` imports; no other command package is imported |
| Robot controller | roboRIO (deploy target `roborio`) | `build.gradle` `deploy { targets { roborio` |
| Java level the project compiles at | 17 | `build.gradle` `sourceCompatibility` / `targetCompatibility` |
| Deploy tasks | `deploy` family. A target named `roborio` and an artifact named `frcJava` are declared; target-derived names (for example `deployfrcJavaroborio`) are **inferred**, not measured here | `build.gradle`; GradleRIO convention |
| Simulation task | `simulateJava` | toolkit's own earlier measurement on WPILib 2026 (`run-pre-deploy.sh`); not re-run in this port |
| Vendor libraries | Phoenix 6 `26.1.3`, REVLib `2026.0.5`, PathplannerLib `2026.1.2`, WPILibNewCommands `1.0.0` | `vendordeps/*.json` |

> **`deploy` is a task family, not a task name.** The permission rules in `.claude/settings.json`
> deny `deploy*` and `*deploy*` for exactly that reason. Do not write or run any of them.

## 2026 changes documented by WPILib

From the "New for 2026" changelog (docs.wpilib.org, fetched 2026-11-30). This is a live page, not a
pinned snapshot.

- `Command.schedule()` is **deprecated**; use `CommandScheduler.getInstance().schedule(...)`.
- `Subsystem.idle()` was added.
- Jaguar and other legacy motor controllers were **removed** from the hardware interfaces.
- Shuffleboard, SmartDashboard, RobotBuilder and PathWeaver are **deprecated** and planned for
  removal in 2027.
- A project from 2025 or earlier must be re-imported because of GradleRIO changes.
- The page adds `Pose3d.nearest()`, `Translation3d.nearest()`, `DCMotor` entries for X44 and Minion,
  and fixes to `TrapezoidProfile`, `Debouncer`, and `PoseEstimator`.

## Do NOT apply these (they are 2027)

If any of these appears in an answer for this project, it is wrong:

- the `org.wpilib` package root, or any import beginning `org.wpilib.`
- `Gamepad` / `NiDsXboxController` as controller replacements (2026 keeps the existing controller
  classes; confirm a name through `frc-docs-checker` before using it)
- Commands v3 / `org.wpilib.command3`, coroutine yielding in commands
- `./gradlew run` as the simulation task, `Systemcore`, JDK 25

When a tutorial or forum answer targets 2027 or a different year, say so and do not carry its
imports forward.

## Facts this host does not claim

- Any class, method, or constructor signature. Check names through `frc-docs-checker`.
- Vendor APIs (CTRE, REV, PathPlanner). They come from the vendordep present in this project.
- The simulation startup banner text for 2026, and `simulateJava` run behavior in this port.
- The Java package for WPILib's own PWM motor controllers and simulation classes in 2026. They were
  not re-established here; confirm them through the checker.

## Refreshing this file

When the project's `build.gradle` or `vendordeps/` change, update the table above from those files
first. Then re-fetch the 2026 changelog and the releases page. Do not add a fact unless its source
can be named in the Source column.

## Sources

- `build.gradle`, `vendordeps/*.json`, `src/` of this repository
- https://docs.wpilib.org/en/stable/docs/yearly-overview/yearly-changelog.html
- https://github.com/wpilibsuite/allwpilib/releases
