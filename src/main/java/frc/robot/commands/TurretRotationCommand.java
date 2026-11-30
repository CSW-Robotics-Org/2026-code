package frc.robot.commands;
import frc.robot.subsystems.Turret;
import frc.robot.subsystems.LimeLight;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.LimelightHelpers;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class TurretRotationCommand extends Command {

    private final Turret turret;
    private final LimeLight limelight;
    public double error;

    // creates a pid for the turret
    private static final PIDController turretPID = new PIDController(0.015, 0.0, 0.0); // Retuned for degree error

    // Set this to the radius of your hub in meters
    private static final double HUB_RADIUS_METERS = 0.5969; // 23.5 inches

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
        error = Math.toDegrees(Math.atan2(hubCenterCameraSpace.getZ(), hubCenterCameraSpace.getX()));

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
