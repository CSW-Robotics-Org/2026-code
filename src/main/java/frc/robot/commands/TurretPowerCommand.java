package frc.robot.commands;
import frc.robot.subsystems.Turret;
import frc.robot.subsystems.LimeLight;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.HubTargeting;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class TurretPowerCommand extends Command {

    private final Turret turret;
    private final LimeLight limelight;
    public double shooterPowerOffset = 0;

    /**
     * Added to the distance to the HUB center before it goes into the shooter power curve below.
     *
     * <p>The curve was fitted by hand when the distance was measured to a point 0.5969 m sideways of
     * the AprilTag, plus a fudge of 0.7 m. The distance is now measured to the real HUB center, which
     * is 0.6035 m BEHIND the tag, so most of that fudge is now counted by the geometry. 0.17 m keeps
     * the curve's inputs within about 4 cm of what they were for head-on shots from 1.5 m to 5 m
     * (the commanded power changes by at most 0.25% of full power, about 14 RPM).
     *
     * <p>This keeps the existing tuning, it is not a new measurement. Re-fit the curve against the
     * distance now shown on the dashboard as "Hub distance (m)" when there is time to shoot.
     */
    private static final double SHOOTER_DISTANCE_CALIBRATION_METERS = 0.17;

    /**
     * Constructor of the command. Sets the shooter power based off of pos data.
     * @param turret (turret)
     * @param limelight (limelight on the turret)
     */
    public TurretPowerCommand(Turret turret, LimeLight limelight) {
        this.turret = turret;
        this.limelight = limelight;
    }

    @Override
    public void execute() {

        

        // // gets the raw limelight data
        double[] raw = limelight.getTargetPoseRobotSpace();
        System.out.println(raw);

        if (raw == null || raw.length < 6 || !limelight.hasTarget()) {
        turret.setShooterMotor(0);
        return;
        }

        // Move the measured tag to the center of the HUB (back into the HUB, and sideways for the
        // 8 offset tags), in the same robot-space frame as the measurement.
        double[] hubPos = HubTargeting.hubCenterFromTagPose(raw, limelight.getTargetId());

        // Not one of the 16 HUB tags, or an unusable reading: no HUB center, so do not spin up.
        if (hubPos == null) {
            turret.setShooterMotor(0);
            return;
        }

        // finds the lateral ground distance to the HUB center using X (forward) and Y (sideways)
        double targetDistance = Math.hypot(hubPos[0], hubPos[1]);
        SmartDashboard.putNumber("Hub distance (m)", targetDistance);
        System.out.println(targetDistance);

        // double yTag = LimelightHelpers.getTY("limelight-front");
        // double xTag = LimelightHelpers.getTX("limelight-front");

        // double targetDistance = Math.hypot(xTag, yTag);
        
        // Quadratic formula for shooter power
        //double shooterPow =0.46 + 0.006 * (targetDistance) + 0.009 * Math.pow(targetDistance, 2);
        double xError = SHOOTER_DISTANCE_CALIBRATION_METERS;
        double shooterPow = (-0.00198003*Math.pow(targetDistance+xError, 2)) + (0.0706291*(targetDistance+xError)) + 0.35214;
        
        // clamps the shooter power
        shooterPow = MathUtil.clamp(shooterPow,-1,1);

        // if the limelight has no target set the shooter power to 0
        if (!limelight.hasTarget()){
            shooterPow = 0;
        }

        // sets the shooter motor
        turret.setShooterMotor(shooterPow + shooterPowerOffset);
        // System.out.println("x = " + hubPos.getX());
        // System.out.println("z = " + hubPos.getZ());
        System.out.println("target distance= " + targetDistance);
        System.out.println("speed=" + shooterPow);
       

    }

    @Override
    public void end(boolean interrupted) {
        turret.setShooterMotor(0);
    }

    @Override
    public boolean isFinished() {
        return false; // never ends on its own
    }

     /**
     * A command to adjust the angle offset of the turret.
     * @param amount (double 0,1 as percentage %) of power to offset by.
     */
    public void adjustPowerOffset(double amount) {
        shooterPowerOffset += amount;
        shooterPowerOffset = MathUtil.clamp(shooterPowerOffset, -1, 1.0);
    }
    
    /**
     * A command that returns the shooter power offset
     * @return shooterPowerOffset (double 0,1)
     */
    public double getPowerOffset() {
        return shooterPowerOffset;
    }

    /**
     * Method to see if we are ready to shoot
     * @return true if the shooter is at speed
     */
    public boolean readyToShoot(){
        return turret.atSpeed();
    }
}
