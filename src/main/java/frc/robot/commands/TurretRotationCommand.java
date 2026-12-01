package frc.robot.commands;
import frc.robot.subsystems.Turret;
import frc.robot.subsystems.LimeLight;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.HubTargeting;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class TurretRotationCommand extends Command {

    private final Turret turret;
    private final LimeLight limelight;
    public double error;

    // creates a pid for the turret
    private static final PIDController turretPID = new PIDController(0.015, 0.0, 0.0); // Retuned for degree error

    /**
     * Constructor of the command. Sets the turret target angle based on pos data.
     * @param turret (turret)
     * @param limelight (limelight on the turret)
     * @param drivetrain (drivetrain for pos estimation)
     */
    public TurretRotationCommand(Turret turret, LimeLight limelight) {
        this.turret = turret;
        this.limelight = limelight;
    }

    @Override
    public void execute() {

        if (!limelight.hasTarget()){
            turret.setRotationMotor(0);
            return;
        }

        // Aim at the center of the HUB, not at the AprilTag the camera happens to see.
        // The Limelight reports where the tag is. HubTargeting moves that point back into the HUB
        // (and sideways for the 8 offset tags) using the official 2026 tag layout, in the same
        // camera-space frame, so everything below works on the HUB center.
        double[] hubCenterCameraSpace = HubTargeting.hubCenterFromTagPose(
            limelight.getTargetPoseCameraSpace(), limelight.getTargetId());

        // Not one of the 16 HUB tags, or an unusable reading: there is no HUB center to aim at,
        // so hold still, the same as when no target is visible.
        if (hubCenterCameraSpace == null) {
            turret.setRotationMotor(0);
            return;
        }

        // Because the Limelight is rotated 90 degrees to the side, the Camera's Z axis (up/down)
        // now represents the physical real-world left/right horizontal axis.
        // Note: If the turret tracks the wrong direction, change `[2]` to `-hubCenterCameraSpace[2]`.
        // (Index 0 is camera X, 2 is camera Z. This line is unchanged from before; only the point
        // it is applied to moved, from the tag to the HUB center.)
        error = Math.toDegrees(Math.atan2(hubCenterCameraSpace[2], hubCenterCameraSpace[0]));
        SmartDashboard.putNumber("Hub aim error (deg)", error);

        // We want angleError -> 0
        double output = -turretPID.calculate(error, 0);
        
        System.out.println("output: " + output);
        System.out.println("Angle Error: " + error);

        // clamp output speed
        output = MathUtil.clamp(output, -0.35, 0.35);
        // Calculate speed and shooter power each tick
        turret.setRotationMotor(output);
    }

    /**
     * Method to see if the turret is pointed the right way
     * @return true if turret is lined up
     */
    public boolean rotationReady(){
        return Math.abs(error) < 2.0; // Ready if within 2 degrees
    }

    @Override
    public void end(boolean interrupted) {
        turret.setRotationMotor(0);
    }

    @Override
    public boolean isFinished() {
        return false; // never ends on its own
    }
}
