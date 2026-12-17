// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Util.Constants.SwerveConstants;
import frc.robot.Util.DashboardConstants;
import swervelib.SwerveDrive;
import swervelib.SwerveModule;
import swervelib.parser.PIDFConfig;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

public class Swerve extends SubsystemBase {

    private final SwerveDrive swerve;

    // live tuning doesn't exist so ._.
    // pid
    private double angleP = 5, angleD = 0;
    private double driveP = 5, driveD = 0;
    // setpoitns
    private double targetAngle = 0, targetSpeed = 0;
    private SwerveModuleState moduleState = new SwerveModuleState(0, Rotation2d.fromDegrees(0));
    
    /** Creates a new Swerve. */
    public Swerve() {
        SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;

        try {
            swerve = new SwerveParser(SwerveConstants.swerveJsonDirectory)
                    .createSwerveDrive(SwerveConstants.maxSpeedMPS, SwerveConstants.startingPos);
        } catch (Exception e) {
            throw new RuntimeException(e);
        }

        swerve.setMotorIdleMode(true);

        // live tuning stuff
        SmartDashboard.putNumber(DashboardConstants.swerveAngleP, angleP);
        SmartDashboard.putNumber(DashboardConstants.swerveAngleD, angleD);

        SmartDashboard.putNumber(DashboardConstants.swerveDriveP, driveP);
        SmartDashboard.putNumber(DashboardConstants.swerveDriveD, driveD);

        SmartDashboard.putNumber(DashboardConstants.swerveDriveSpeed, targetSpeed);
        SmartDashboard.putNumber(DashboardConstants.swerveTargetAngle, targetAngle);
    }

    @Override
    public void periodic() {
        swerve.updateOdometry();
        updatePIDValues();
    }

    // pubic methods 

    /**
     * Gets the max angular velocity of the robot
     *
     * @return the chassis max angular velocity
     */
    public double getMaximumAngularVelocity(){
        return swerve.getMaximumChassisAngularVelocity();
    }
    /**
     * Gets the max velocity of the robot
     *
     * @return the chassis max velocity
     */
    public double getMaximumVelocity(){
        return swerve.getMaximumChassisVelocity();
    }

    // private methods

    /**
     * when called gets the smart dashboard values and updates pid for swerve
     */
    public void updatePIDValues() {
        double newAngleP = SmartDashboard.getNumber(DashboardConstants.swerveAngleP, angleP);
        double newAngleD = SmartDashboard.getNumber(DashboardConstants.swerveAngleD, angleD);
        double newDriveP = SmartDashboard.getNumber(DashboardConstants.swerveDriveP, driveP);
        double newDriveD = SmartDashboard.getNumber(DashboardConstants.swerveDriveD, driveD);

        if (newAngleP != angleP || newAngleD != angleD || newDriveP != driveP || newDriveD != driveD) {
            angleP = newAngleP;
            angleD = newAngleD;
            driveP = newDriveP;
            driveD = newDriveD; 

            PIDFConfig angleConfig = new PIDFConfig(angleP, 0, angleD, 0);
            PIDFConfig driveConfig = new PIDFConfig(driveP, 0, driveD, 0);
            for (SwerveModule swerveModule : swerve.getModules()) {
                swerveModule.setAnglePIDF(angleConfig);
                swerveModule.setDrivePIDF(driveConfig);
                // swerveModule.getAngleMotor().configurePIDF(angleConfig);
            }
        }
    }

    // COMANDS

    /**
     * use this to drive
     * because of the conditions you see on @param x and @param y every controller input
     * has to be all be inverted
     * @param x             positive moves you away from the driverstation
     * @param y             positive y brings moves you left form the diverstation
     * @param rotation      rotate - positive is counterclockwise
     * @param fieldRelative true makes it field relative
     * @return the command to drive
     */
    public Command drive(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rotation, BooleanSupplier fieldRelative) {
    return run(
        () -> {
            // if on red team invert controls
            int inversion = 1;
            if (fieldRelative.getAsBoolean() && DriverStation.getAlliance().get() == DriverStation.Alliance.Red) {
                inversion = -1;
            }

            // drive
            swerve.drive(   
                new Translation2d(
                    x.getAsDouble() * getMaximumVelocity() * inversion, 
                    y.getAsDouble() * getMaximumVelocity() * inversion
                ),
                rotation.getAsDouble() * getMaximumAngularVelocity(),
                fieldRelative.getAsBoolean(),
                false
            );
        });
    }

    /**
     * The primary method for controlling the drivebase. Takes a
     * {@link Translation2d} and a rotation rate, and
     * calculates and commands module states accordingly. Can use either open-loop
     * or closed-loop velocity control for
     * the wheel velocities. Also has field- and robot-relative modes, which affect
     * how the translation vector is used.
     *
     * @param translation   {@link Translation2d} that is the commanded linear
     *                      velocity of the robot, in meters per
     *                      second. In robot-relative mode, positive x is torwards
     *                      the bow (front) and positive y is
     *                      torwards port (left). In field-relative mode, positive x
     *                      is away from the alliance wall
     *                      (field North) and positive y is torwards the left wall
     *                      when looking through the driver station
     *                      glass (field West).
     * @param rotation      Robot angular rate, in radians per second. CCW positive.
     *                      Unaffected by field/robot
     *                      relativity.
     * @param fieldRelative Drive mode. True for field-relative, false for
     *                      robot-relative.
     */
    public Command drive(Translation2d speeds, Double rotation, Boolean fieldRelative) {
        return run(
            () -> swerve.drive(speeds, rotation, fieldRelative, false));
    }

    /** Zero the gyro heading */
    public Command zeroGyro() {
        return runOnce(swerve::zeroGyro).withName("Zero Gyro");
    }

    /**
     * while this command is running it will get the values from
     * {@link SmartDashboard} and apply them to all the modules make 
     * sure {@link #updatePIDValues()} is being called to update the pid
     * values from {@link SmartDashboard}
     * 
     * @return the command to run
     */
    public Command liveTuneModules() {
        return runEnd(
            () -> {
                // get valyes
                double angle = SmartDashboard.getNumber(DashboardConstants.swerveTargetAngle, 0);
                double speed = SmartDashboard.getNumber(DashboardConstants.swerveDriveSpeed, 0);

                if (angle != targetAngle || speed != targetSpeed) {
                    targetAngle = angle;
                    targetSpeed = speed;
                    moduleState = new SwerveModuleState(targetSpeed, Rotation2d.fromDegrees(targetAngle));
                }

                for (SwerveModule module : swerve.getModules()) {
                    
                    // SwerveModuleState[] moduleStates = {moduleState, moduleState, moduleState, moduleState};
                    // module.setAngle(targetAngle);
                    // module.getDriveMotor().set(targetSpeed);

                    module.setDesiredState(moduleState, false, 0);
                    // swerve.setModuleStates(moduleStates, false);
                }
                
            },
            () -> {
                moduleState = new SwerveModuleState(0, Rotation2d.fromDegrees(targetAngle));
                // stop drive motors when live tune turns off
                for (SwerveModule module : swerve.getModules()) {
                    module.setDesiredState(moduleState, false, 0);
                }
            }
        );
    }
}
