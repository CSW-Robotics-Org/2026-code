package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.HubTargeting;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.LimeLight;
import frc.robot.subsystems.Turret;

 

public class TurretTracking2 extends Command{

    // creates a pid for the turret
    // 0004
    //004
    //016
    private static final PIDController turretPID = new PIDController(0.015, 0, 0.0);

    public double tagError;

    private final Turret turret;
    private final LimeLight limelight;
    
    /**
     * Constructor of the command. Sets the turret target angle based on pos data.
     * @param turret (turret)
     * @param limelight (limelight on the turret)
     */
    public TurretTracking2(Turret turret, LimeLight limelight) {
        this.turret = turret;
        this.limelight = limelight;
    } 

    public void execute() {

        // if we cant see a tag dont move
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
        tagError = Math.toDegrees(Math.atan2(hubCenterCameraSpace[2], hubCenterCameraSpace[0]));
        SmartDashboard.putNumber("Hub aim error (deg)", tagError);

        double PIDoutput = -turretPID.calculate(tagError, 0);
        
        PIDoutput = MathUtil.clamp(PIDoutput, -0.35, 0.35);
        
        System.out.println("tag error: " + tagError);
        System.out.println("PIDoutput: " + PIDoutput);

        turret.setRotationMotor(PIDoutput);
    }

    public boolean rotationReady(){
        return Math.abs(tagError) < 2.0;
    }

    public void end(boolean interrupted) {
        turret.setRotationMotor(0);
    }

    public boolean isFinished() {
        return false; // never ends on its own
    }

}
