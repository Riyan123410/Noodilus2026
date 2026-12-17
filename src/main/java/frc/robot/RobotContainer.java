// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Util.DashboardConstants;
import frc.robot.subsystems.Swerve;

public class RobotContainer {

    // controller
    private final CommandXboxController driver = new CommandXboxController(0);

    // subsystems
    private final Swerve swerve = new Swerve();

    public RobotContainer() {
        // tuning
        SmartDashboard.putBoolean(DashboardConstants.swerveLiveTune, false);

        // default commands
        swerve.setDefaultCommand(
            swerve.drive(
                () -> -MathUtil.applyDeadband(driver.getLeftY(), 0.05),
                () -> -MathUtil.applyDeadband(driver.getLeftX(), 0.05),
                () -> -MathUtil.applyDeadband(driver.getRightX(), 0.05),
                () -> !driver.a().getAsBoolean()
            )
        );

        configureBindings();
        configureDashboardBindings();
    }

    private void configureBindings() {

        driver.b().onTrue(swerve.zeroGyro());

        
    }

    private void configureDashboardBindings() {
        // run command while this is true
        new Trigger(() -> SmartDashboard.getBoolean(DashboardConstants.swerveLiveTune, false))
            .whileTrue(swerve.liveTuneModules());
    }

    public Command getAutonomousCommand() {
        return Commands.print("No autonomous command configured");
    }
}
