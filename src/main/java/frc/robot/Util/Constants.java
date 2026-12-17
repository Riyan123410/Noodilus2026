// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Util;

import java.io.File;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Filesystem;

/** Add your docs here. */
public class Constants {

    public static final class ControllerConstants {
        public static final int leftXAxis = 0;
        public static final int leftYAxis = 1;
        public static final int rightXAxis = 4;
        public static final int rightYAxis = 5;
        public static final int leftTriggerAxis = 2;
        public static final int rightTriggerAxis = 3;
    }

    public static final class SwerveConstants {

        public static final File swerveJsonDirectory = new File(Filesystem.getDeployDirectory(), "swerve");
        public static final Pose2d startingPos = new Pose2d(
            new Translation2d(3, 3),
            new Rotation2d(0)
        );

        public static final double maxSpeedMPS = 5.1;


    }
}
