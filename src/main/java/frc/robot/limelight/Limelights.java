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

import frc.robot.subsystems.Field;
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

	public Limelights(){
		hubPose = Field.isRed()?redHubPose:blueHubPose;
		hubPose = redHubPose;
		vhubPose = hubPose;
	}

	public static double rhc = 0;
	public static double bhc = 0;

	public Command setRed()
	{
		rhc++;
		return new InstantCommand(()->hubPose = redHubPose);
	}

	public Command setBlue()
	{
		bhc++;
		return new InstantCommand(()->hubPose = blueHubPose);
	}

	public static void setPose(Translation2d a)
	{
		vhubPose = new Pose2d(a, Rotation2d.kZero);
	}

	@Override
	public void periodic()
	{
		SmartDashboard.putNumber("Red Hub Button", rhc);
		SmartDashboard.putNumber("Blue Hub Button", bhc);
		robotPose = RobotContainer.getDrive().getPose();

		xDist = hubPose.getX()-robotPose.getX();
		yDist = hubPose.getY()-robotPose.getY();
		SmartDashboard.putNumber("x dist", xDist);
		SmartDashboard.putNumber("y dist", yDist);
		hubDist = Math.sqrt(Math.pow(xDist, 2)  + Math.pow(yDist, 2));

		Transform2d a = hubPose.minus(robotPose);
		hubDist = Math.sqrt(Math.pow(a.getX(), 2)  + Math.pow(a.getY(), 2));
		SmartDashboard.putNumber("Hub dist", hubDist);
		//degrees
		angle = Math.toDegrees(Math.atan(Math.abs(yDist)/Math.abs(xDist)));


		if(yDist>0)
			angle = -angle;
		if(Field.isRed())
			angle = - angle;


		vxDist = vhubPose.getX()-robotPose.getX();
		vyDist = vhubPose.getY()-robotPose.getY(); 
		SmartDashboard.putNumber("vx dist", vxDist);
		SmartDashboard.putNumber("vy dist", vyDist);
		vhubDist = Math.sqrt(Math.pow(vxDist, 2)  + Math.pow(vyDist, 2));
		SmartDashboard.putNumber("vHub dist", vhubDist);
		//degrees
		vangle = Math.toDegrees(Math.atan(Math.abs(vyDist)/Math.abs(vxDist)));



		if(yDist>0)
			vangle = -vangle;
		if(Field.isRed())
			vangle = - vangle;
		SmartDashboard.putNumber("the calc angle", vangle);
		SmartDashboard.putNumber("V Pose.heading", vhubPose.getTranslation().minus(robotPose.getTranslation()).getAngle().getDegrees());
	}

	/**
	 * 
	 * @return calculated angle
	 */
	public static double getAngle()
	{
		return angle;
	}

	public static double getVAngle()
	{
		return vangle;
	}

	public static double getHubDist()
	{
		return hubDist;
	}

	/**
	 * calculates the desured speed based on robot and hub pose
	 * contains 5 options and can be adjusted in three different ways based on the degree of accuracy
	 * @return shooter speed for current distance away from hub
	 */
	public static double calculateSpeed()
	{
		double x = hubDist/0.0254+29.5;
		double calc1 = 124.715 - 0.0000594399*Math.sqrt(2.18551*1000000000000.0 - 7.5238*1000000000*x);

		double calc2 = -Math.sqrt(Math.pow(9.38333,2)/(4*Math.pow(0.037619,2)) + -(x + 294.64286)/0.037619) - 9.38333/(2*(-0.037619));

		x=hubDist + 0.0254*-25 + 0.0;

		double calc4 = 0.0866759*x +0.295338;

		double calc3 = 1.2414211858866249 - 1.1639349265118148*0.000001*Math.sqrt(5.96840442653*100000000000.0 - 7.684512*10000000000.0 *x);

		double fresh = 0.0684668*x + 0.362103;

		SmartDashboard.putNumber("calc1", calc1);
		SmartDashboard.putNumber("calc2", calc2);
		SmartDashboard.putNumber("calc3", calc3);
		SmartDashboard.putNumber("calc4", calc4);
		SmartDashboard.putNumber("fres", fresh);
		return fresh;
	}
	//124.715 ± 0.0000594399 sqrt(2.18551×10^12 - 7.5238×10^9 x)
	//f(x) = -sqrt(9.38333^2/(4×0.037619^2) + -(x + 294.64286)/0.037619) - 9.38333/(2×(-0.037619))

	/**
	 * UNFINISHED
	 * @return passing motor speed
	 */
	public static double calcPassingSpeed()
	{
		// double x = robotPose.getX()-1;

		return 0.9;
	}

	private static Field2d vhubField = new Field2d();
	public static void calcvhub()
	{
		vhubField.setRobotPose(vhubPose);
		SmartDashboard.putData("virtualhub", vhubField);
	}

	public static Pose2d aimWhileMoving(
		Pose2d robotPose,
		Pose2d targetPose,
		double robotVx,
		double robotVy,
		double projectileSpeed) {

		// Extract positions
		double robotargetX = robotPose.getX();
		double robotargetY = robotPose.getY();
		double targetX = targetPose.getX();
		double targetY = targetPose.getY();

		// Relative position vector D = T - R
		double Dx = targetX - robotargetX;
		double Dy = targetY - robotargetY;

		// Target velocitargetY in robot frame = -robot velocitargetY
		double Vx = -robotVx;
		double Vy = -robotVy;

		// Quadratic coefficients for solving time t
		double a = (Vx * Vx + Vy * Vy) - projectileSpeed * projectileSpeed;
		double b = 2 * (Dx * Vx + Dy * Vy);
		double c = Dx * Dx + Dy * Dy;

		double discriminant = b * b - 4 * a * c;
		if (discriminant < 0) {
			return null; // No real solution
		}

		double t = (-b - Math.sqrt(discriminant)) / (2 * a);
		if (t <= 0) {
			return null; // No positive solution
		}

		// Compute virtual target position
		double rtargetX = targetX + Vx * t;
		double rtargetY = targetY + Vy * t;

		// Compute heading from robot to virtual target
		double heading = Math.atan2(rtargetY - robotargetY, rtargetX - robotargetX);

		return new Pose2d(rtargetX, rtargetY, new Rotation2d(heading));
	}

	/**
	 * UNFINISHED
	 * map for distance from hub to shooter power values 
	 * must be determined experimentally in order to have accurate interpolation for values
	 */
	private static final InterpolatingTreeMap<Double, Double> map =
     	new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), Interpolator.forDouble());

	static {
		map.put(2.1, 0.48);
	}
}

