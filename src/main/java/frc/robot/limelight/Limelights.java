package frc.robot.limelight;

import java.util.ArrayList;
import java.util.Arrays;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.Interpolator;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static frc.robot.Constants.*;

import frc.robot.RobotContainer;

public class Limelights extends SubsystemBase{
	private static Pose2d robotPose;

	private static Pose2d hubPose;

	private static double hubDist;
	private static double xDist;
	private static double yDist;
	private static double angle;

	private static double vhubDist;
	private static double vxDist;
	private static double vyDist;
	private static double vangle;

	private static Pose2d vhubPose;

	private static ArrayList<Pose2d> poseTable = new ArrayList<>(Arrays.asList(new Pose2d()));
	private static ArrayList<Double> xList = new ArrayList<>();
	private static ArrayList<Double> yList = new ArrayList<>();
}