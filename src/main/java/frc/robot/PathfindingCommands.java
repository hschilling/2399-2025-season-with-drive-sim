// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;

/**
 * Factory class for creating pathfinding commands and predefined field poses.
 * These commands can be used in autonomous routines, teleop button bindings, or any command sequences.
 * Keeps pathfinding-related code organized and separate from RobotContainer.
 */
public class PathfindingCommands {

    /**
     * Predefined poses for common field positions.
     * All coordinates are in meters, rotations in degrees.
     */
    public static final class Poses {
        public static final Pose2d MIDDLE_L1 = new Pose2d(5.869148, 4.03, Rotation2d.fromDegrees(90));
        public static final Pose2d PROCESSOR_SIDE_L1 = new Pose2d(5.174574, 2.834512, Rotation2d.fromDegrees(120));
        public static final Pose2d PROCESSOR_HUMAN_STATION = new Pose2d(1.35554, 0.83016, Rotation2d.fromDegrees(234));
        public static final Pose2d NON_PROCESSOR_SIDE_L1 = new Pose2d(5.174574, 5.225488, Rotation2d.fromDegrees(-60));
        public static final Pose2d NON_PROCESSOR_HUMAN_STATION = new Pose2d(1.35039909, 7.57016579, Rotation2d.fromDegrees(126));
    }

    /**
     * Factory method to create pathfinding commands with a target pose.
     * Creates a fresh command instance each time it's called, allowing the same
     * pose to be used in multiple command sequences.
     *
     * @param name The name for the command (for debugging/logging)
     * @param targetPose The target pose to pathfind to
     * @param constraints The path constraints (max velocity, acceleration, etc.)
     * @return A new pathfinding command instance
     */
    public static Command createPathfindCommand(String name, Pose2d targetPose, PathConstraints constraints) {
        return AutoBuilder.pathfindToPose(targetPose, constraints, 0).withName(name);
    }

    /**
     * Factory method to create pathfinding commands with individual parameters.
     * Creates a fresh command instance each time it's called.
     *
     * @param name The name for the command
     * @param x The target x position in meters
     * @param y The target y position in meters
     * @param rotationDegrees The target rotation in degrees
     * @param constraints The path constraints to use
     * @return A new pathfinding command instance
     */
    public static Command createPathfindCommand(String name, double x, double y, double rotationDegrees, PathConstraints constraints) {
        return createPathfindCommand(name, new Pose2d(x, y, Rotation2d.fromDegrees(rotationDegrees)), constraints);
    }
}
