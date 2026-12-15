// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.Utils;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;

    private final RobotContainer m_robotContainer;
    private final Field2d m_field = new Field2d();

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    private final boolean kUseLimelight = true;

    public Robot() {
        m_robotContainer = new RobotContainer();
        SmartDashboard.putData("Field", m_field);
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run();
        m_field.setRobotPose(m_robotContainer.drivetrain.getState().Pose);

        if (kUseLimelight) {
            var llMeasurement = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight");
            if (llMeasurement != null && llMeasurement.tagCount > 0) {
               
                boolean rejectUpdate = llMeasurement.tagCount == 1
                    && llMeasurement.rawFiducials.length == 1
                    && llMeasurement.rawFiducials[0].ambiguity > 0.7;

                if (!rejectUpdate) {
                    m_robotContainer.drivetrain.setVisionMeasurementStdDevs(
                        VecBuilder.fill(0.5, 0.5, 9999999)
                    );
                    m_robotContainer.drivetrain.addVisionMeasurement(
                        llMeasurement.pose,
                        Utils.fpgaToCurrentTime(llMeasurement.timestampSeconds)
                    );
                }
            }
        }
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationPeriodic() {}
}