package frc.robot.autos;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.command2.Command;

import java.util.function.Supplier;

public record AutoProfile(
	Supplier<Command> commandFactory,
	Supplier<Pose2d> startPose
) {}