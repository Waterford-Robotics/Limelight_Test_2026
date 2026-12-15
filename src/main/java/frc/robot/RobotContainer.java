package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class RobotContainer {
    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    // 1. Added Idle request for safe disabling
    private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

    private final Telemetry logger = new Telemetry(MaxSpeed);
    private final CommandXboxController joystick = new CommandXboxController(0);
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // Default teleop drive
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate)
            )
        );

        // 2. Restored CTRE safety binding: put motors in Idle when disabled
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        // Binding 1: Reset odometry to (0, 0) facing downfield (0 degrees in Blue-origin coordinates)
        joystick.y().onTrue(
            drivetrain.runOnce(() -> drivetrain.resetPose(new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(0))))
        );

        // Binding 2: Hold 'A' to move to (3.0, 3.0) facing left (+90 degrees)
        joystick.a().whileTrue(
            pathfindToTarget(new Pose2d(3.0, 3.0, Rotation2d.fromDegrees(90)))
        );

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    /**
     * Generates an on-the-fly path from the robot's current pose to targetPose,
     * routing around obstacles defined in PathPlanner's navgrid.json.
     */
    public Command pathfindToTarget(Pose2d targetPose) {
        // Conservative constraints for initial testing (increase once verified)
        PathConstraints constraints = new PathConstraints(
            2.0, 2.0, // Max velocity (m/s), Max accel (m/s^2) - lowered from 3.0 for safe first test
            Math.PI, 2 * Math.PI      // Max angular vel (rad/s), Max angular accel (rad/s^2)
        );

        return AutoBuilder.pathfindToPose(
            targetPose,
            constraints,
            0.0 // Goal end velocity (m/s)
        );
    }

    public Command getAutonomousCommand() {
        return pathfindToTarget(new Pose2d(3.0, 3.0, Rotation2d.fromDegrees(90)));
    }
}