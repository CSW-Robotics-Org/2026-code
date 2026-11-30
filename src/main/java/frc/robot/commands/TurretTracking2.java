package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.LimelightHelpers;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.LimeLight;
import frc.robot.subsystems.Turret;

 

public class TurretTracking2 extends Command{

    // creates a pid for the turret
    // 0004
    //004
    //016
    private static final PIDController turretPID = new PIDController(0.015, 0, 0.0);

    // Set this to the radius of your hub in meters
    private static final double HUB_RADIUS_METERS = 0.5;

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

        // Get 3D pose of the tag in Camera Space
        Pose3d tagPoseCameraSpace = LimelightHelpers.getTargetPose3d_CameraSpace("limelight-front");

        // Offset backwards (-X) into the hub by the hub's radius
        Transform3d tagToHubCenter = new Transform3d(
            new Translation3d(-HUB_RADIUS_METERS, 0, 0),
            new Rotation3d()
        );
        Pose3d hubCenterCameraSpace = tagPoseCameraSpace.transformBy(tagToHubCenter);

        // Because the Limelight is rotated 90 degrees to the side, the Camera's Z axis (up/down) 
        // now represents the physical real-world left/right horizontal axis. 
        // Note: If the turret tracks the wrong direction, change `getZ()` to `-hubCenterCameraSpace.getZ()`.
        tagError = Math.toDegrees(Math.atan2(hubCenterCameraSpace.getZ(), hubCenterCameraSpace.getX()));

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
