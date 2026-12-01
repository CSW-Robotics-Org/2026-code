package frc.robot;

import edu.wpi.first.util.datalog.BooleanLogEntry;
import edu.wpi.first.util.datalog.DataLog;
import edu.wpi.first.util.datalog.DoubleLogEntry;
import edu.wpi.first.util.datalog.StringLogEntry;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Turret;

/**
 * Records battery voltage and robot actions to a WPILib .wpilog file on the roboRIO.
 *
 * What ends up in the log:
 *  - /Battery/*      battery voltage, brownout flag, CAN bus utilization (every 20 ms)
 *  - /Match/*        mode changes, alliance, event/match info, FMS state, match time
 *  - /Commands/*     every command that starts, finishes, or is interrupted
 *  - /Mechanisms/*   shooter / feeder / intake target vs. actual RPM
 *  - joystick axes and buttons (via DriverStation.startDataLog) -> every button press
 *  - console output and all NetworkTables values (via DataLogManager)
 *
 * Open the resulting file in AdvantageScope.
 */
public class MatchLogger {
    private final Turret turret;
    private final Intake intake;

    private final DoubleLogEntry batteryVolts;
    private final BooleanLogEntry brownedOut;
    private final DoubleLogEntry canUtilization;

    private final StringLogEntry commandEvents;
    private final StringLogEntry modeLog;
    private final DoubleLogEntry matchTime;

    private final DoubleLogEntry shooterRpm;
    private final DoubleLogEntry shooterTargetRpm;
    private final DoubleLogEntry feederTargetRpm;
    private final DoubleLogEntry intakeTargetRpm;

    private String lastMode = "";
    private boolean lastFmsAttached = false;

    public MatchLogger(Turret turret, Intake intake) {
        this.turret = turret;
        this.intake = intake;

        // Starts the log file (default: /home/lvuser/logs on the roboRIO, or a USB stick
        // in the roboRIO's USB port if one is plugged in). Console output is captured too.
        DataLogManager.start();
        DataLogManager.logNetworkTables(true);
        DataLog log = DataLogManager.getLog();

        // Driver station state + all joystick axes/buttons/POVs, timestamped.
        DriverStation.startDataLog(log, true);

        batteryVolts = new DoubleLogEntry(log, "/Battery/VoltageV");
        brownedOut = new BooleanLogEntry(log, "/Battery/BrownedOut");
        canUtilization = new DoubleLogEntry(log, "/Battery/CANBusUtilization");

        commandEvents = new StringLogEntry(log, "/Commands/Events");
        modeLog = new StringLogEntry(log, "/Match/Mode");
        matchTime = new DoubleLogEntry(log, "/Match/MatchTimeSec");

        shooterRpm = new DoubleLogEntry(log, "/Mechanisms/ShooterRPM");
        shooterTargetRpm = new DoubleLogEntry(log, "/Mechanisms/ShooterTargetRPM");
        feederTargetRpm = new DoubleLogEntry(log, "/Mechanisms/FeederTargetRPM");
        intakeTargetRpm = new DoubleLogEntry(log, "/Mechanisms/IntakeTargetRPM");

        // Log every command lifecycle event. These callbacks run on the scheduler thread
        // (the main loop) and only append to the log, so they are cheap and non-blocking.
        CommandScheduler scheduler = CommandScheduler.getInstance();
        scheduler.onCommandInitialize(cmd -> commandEvents.append("START " + cmd.getName()));
        scheduler.onCommandFinish(cmd -> commandEvents.append("END " + cmd.getName()));
        scheduler.onCommandInterrupt(cmd -> commandEvents.append("INTERRUPTED " + cmd.getName()));
    }

    /** Call once per cycle from Robot.robotPeriodic(). */
    public void periodic() {
        // --- battery / power ---
        batteryVolts.append(RobotController.getBatteryVoltage());
        brownedOut.append(RobotController.isBrownedOut());
        canUtilization.append(RobotController.getCANStatus().percentBusUtilization);

        // --- match context ---
        matchTime.append(Timer.getMatchTime());
        logModeAndMatchInfoOnChange();

        // --- mechanisms (targets are fields the subsystems already expose) ---
        shooterRpm.append(turret.s_encoder.getVelocity());
        shooterTargetRpm.append(turret.targetRPM);
        feederTargetRpm.append(turret.ftargetRPM);
        intakeTargetRpm.append(intake.intakeTargetRPM);
    }

    private void logModeAndMatchInfoOnChange() {
        String mode;
        if (DriverStation.isEStopped()) {
            mode = "ESTOP";
        } else if (DriverStation.isDisabled()) {
            mode = "DISABLED";
        } else if (DriverStation.isAutonomous()) {
            mode = "AUTO";
        } else if (DriverStation.isTeleop()) {
            mode = "TELEOP";
        } else if (DriverStation.isTest()) {
            mode = "TEST";
        } else {
            mode = "UNKNOWN";
        }

        boolean fmsAttached = DriverStation.isFMSAttached();

        if (!mode.equals(lastMode) || fmsAttached != lastFmsAttached) {
            lastMode = mode;
            lastFmsAttached = fmsAttached;

            String alliance = DriverStation.getAlliance()
                    .map(a -> a.name())
                    .orElse("unknown");

            modeLog.append(mode
                    + " | alliance=" + alliance
                    + " | fms=" + fmsAttached
                    + " | event=" + DriverStation.getEventName()
                    + " | matchType=" + DriverStation.getMatchType()
                    + " | match=" + DriverStation.getMatchNumber()
                    + " | replay=" + DriverStation.getReplayNumber());
        }
    }
}
