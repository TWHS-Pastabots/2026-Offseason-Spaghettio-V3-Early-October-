package frc.robot.subsystems;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.studica.frc.Navx;

import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.ADIS16470_IMU;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.Constants;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.LimelightConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.FieldConstants;
import frc.robot.Robot;
import frc.robot.limelight.LimelightHelpers;
import frc.robot.limelight.Limelights;

import static edu.wpi.first.units.Units.Degree;
import static edu.wpi.first.units.Units.DegreesPerSecond;


/**
 * Swerve drivetrain with four MAXSwerve modules, Limelight vision fusion, and
 * PathPlanner auto.
 */
public class DriveSubsystem extends SubsystemBase {

	private final EasySwerveModule m_frontLeft = new EasySwerveModule(
      DriveConstants.kFrontLeftDrivingCanId,
      DriveConstants.kFrontLeftTurningCanId,
      DriveConstants.kFrontLeftChassisAngularOffset,
      DriveConstants.kFrontLeftDrivingMotorOnBottom,
      DriveConstants.kFrontLeftTurningMotorOnBottom
    );

  private final EasySwerveModule m_frontRight = new EasySwerveModule(
      DriveConstants.kFrontRightDrivingCanId,
      DriveConstants.kFrontRightTurningCanId,
      DriveConstants.kFrontRightChassisAngularOffset,
      DriveConstants.kFrontRightDrivingMotorOnBottom,
      DriveConstants.kFrontRightTurningMotorOnBottom
    );

  private final EasySwerveModule m_rearLeft = new EasySwerveModule(
      DriveConstants.kRearLeftDrivingCanId,
      DriveConstants.kRearLeftTurningCanId,
      DriveConstants.kRearLeftChassisAngularOffset,
      DriveConstants.kRearLeftDrivingMotorOnBottom,
      DriveConstants.kRearLeftTurningMotorOnBottom
    );

  private final EasySwerveModule m_rearRight = new EasySwerveModule(
      DriveConstants.kRearRightDrivingCanId,
      DriveConstants.kRearRightTurningCanId,
      DriveConstants.kRearRightChassisAngularOffset,
      DriveConstants.kRearRightDrivingMotorOnBottom,
      DriveConstants.kRearRightTurningMotorOnBottom
    );

	private final Navx m_gyro = new Navx(Navx.Port.kUSB1);

	// private static final Navx m_gyro = new Navx(21);

	private final Field2d m_field2d = new Field2d();

	private boolean aligning = false;
	private boolean shooting = false;
	private double alignRotSpeed = 0.0;
	private double targetHeading = 0.0;
	private final PIDController thetaController = new PIDController(0.08, 0,0.005);

			
	// Pose estimator with vision fusion
	public SwerveDrivePoseEstimator m_poseEstimator = new SwerveDrivePoseEstimator(
		DriveConstants.kDriveKinematics,
		Rotation2d.fromDegrees(getHeading()),
			new SwerveModulePosition[] {
				m_frontLeft.getPosition(),
				m_frontRight.getPosition(),
				m_rearLeft.getPosition(),
				m_rearRight.getPosition(),
			},
		new Pose2d(3, 3, new Rotation2d()),
		LimelightConstants.m_stateStdDevs,
		LimelightConstants.m_visionStdDevs);

	/** Creates a new DriveSubsystem. */
	public DriveSubsystem() {
		// Usage reporting for MAXSwerve template
		HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_MaxSwerve);
		SmartDashboard.putData("FFFFF", m_field2d);

		thetaController.enableContinuousInput(-180, 180);
		thetaController.setTolerance(0.5);

		


		RobotConfig config = new RobotConfig(
			63.5,
			8.885,
			new ModuleConfig(
				3*0.0254 / 2,
				DriveConstants.kMaxSpeedMetersPerSecond,
				1.2,
				DCMotor.getNeoVortex(1).withReduction(45*22/15/13),
				60,
				1),
			new Translation2d(DriveConstants.kWheelBase / 2, DriveConstants.kTrackWidth / 2),
			new Translation2d(DriveConstants.kWheelBase / 2, -DriveConstants.kTrackWidth / 2),
			new Translation2d(-DriveConstants.kWheelBase / 2, DriveConstants.kTrackWidth / 2),
			new Translation2d(-DriveConstants.kWheelBase / 2, -DriveConstants.kTrackWidth / 2));

		AutoBuilder.configure(
			this::getPose,
			this::resetOdometry,
			() -> DriveConstants.kDriveKinematics.toChassisSpeeds(
				m_frontLeft.getState(),
				m_frontRight.getState(),
				m_rearLeft.getState(),
				m_rearRight.getState()),
			(speeds, feedforwards) -> {
				var states = DriveConstants.kDriveKinematics.toSwerveModuleStates(speeds);
				setModuleStates(states);
			},
			new PPHolonomicDriveController(
				new PIDConstants(AutoConstants.kPXController, 0, 0),
				new PIDConstants(0, 0)),
			config,
				() -> {
					var alliance = DriverStation.getAlliance();
					if (alliance.isPresent()) 
					{
						return alliance.get().equals(DriverStation.Alliance.Red);
					}
					return false;
				},
				this);
	}

	/**
	 * Returns the currently-estimated pose of the robot.
	 *
	 * @return The pose.
	 */
	public Pose2d getPose() 
	{
		if(Field.isRed())
			return new Pose2d(m_poseEstimator.getEstimatedPosition().getTranslation(), Rotation2d.fromDegrees(180-getHeading()));
		return new Pose2d(m_poseEstimator.getEstimatedPosition().getTranslation(), Rotation2d.fromDegrees(-getHeading()));
		// return m_poseEstimator.getEstimatedPosition();
	}

	/**
	 * Resets the odometry to the specified pose.
	 *
	 * @param pose The pose to which to set the odometry.
	 */
	public void resetOdometry(Pose2d pose) {
		m_poseEstimator.resetPosition(
			Rotation2d.fromDegrees(getHeading()),
			new SwerveModulePosition[] {
				m_frontLeft.getPosition(),
				m_frontRight.getPosition(),
				m_rearLeft.getPosition(),
				m_rearRight.getPosition(),
			},
			pose);
	}

	/**
	 * Method to drive the robot using joystick info.
	 *
	 * @param xSpeed        Speed of the robot in the x direction (forward).
	 * @param ySpeed        Speed of the robot in the y direction (sideways).
	 * @param rot           Angular rate of the robot.
	 * @param fieldRelative Whether the provided x and y speeds are relative to the
	 *                      field.
	 */
	public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
		// Convert the commanded speeds into the correct units for the drivetrain
		double xSpeedDelivered = xSpeed * DriveConstants.kMaxSpeedMetersPerSecond;
		double ySpeedDelivered = ySpeed * DriveConstants.kMaxSpeedMetersPerSecond;
		double rotDelivered = rot * DriveConstants.kMaxAngularSpeed;


		if (aligning || shooting) {
			rotDelivered = alignRotSpeed;
		}

		var swerveModuleStates =
			DriveConstants.kDriveKinematics.toSwerveModuleStates(
				fieldRelative
				? ChassisSpeeds.fromFieldRelativeSpeeds(
					xSpeedDelivered,
					ySpeedDelivered,
					rotDelivered,
					Rotation2d.fromDegrees(-getHeading()))
				: new ChassisSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered));
		SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, DriveConstants.kMaxSpeedMetersPerSecond);
		m_frontLeft.setDesiredState(swerveModuleStates[0]);
		m_frontRight.setDesiredState(swerveModuleStates[1]);
		m_rearLeft.setDesiredState(swerveModuleStates[2]);
		m_rearRight.setDesiredState(swerveModuleStates[3]);
	}

	/** Returns the robot's field-relative velocity from swerve module states. */
	public Translation2d getFieldRelativeVelocity() {
		ChassisSpeeds robotSpeeds = DriveConstants.kDriveKinematics.toChassisSpeeds(
			m_frontLeft.getState(),
			m_frontRight.getState(),
			m_rearLeft.getState(),
			m_rearRight.getState());
		return new Translation2d(robotSpeeds.vxMetersPerSecond, robotSpeeds.vyMetersPerSecond)
				.rotateBy(getPose().getRotation());
	}

	/** Sets the wheels into an X formation to prevent movement. */
	public void setX() {
		m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
		m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
		m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
		m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
	}

	//** Inputdeadband for controller inputs */
	public double inputDeadband(double input)
	{
    		return Math.abs(input)>OIConstants.kDriveDeadband? input*input*input*input*input : 0;
  	}

	/**
	 * Sets the swerve ModuleStates.
	 *
	 * @param desiredStates The desired SwerveModule states.
	 */
	public void setModuleStates(SwerveModuleState[] desiredStates) 
	{
		SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);
		m_frontLeft.setDesiredState(desiredStates[0]);
		m_frontRight.setDesiredState(desiredStates[1]);
		m_rearLeft.setDesiredState(desiredStates[2]);
		m_rearRight.setDesiredState(desiredStates[3]);
	}

	/**
	 * Returns true if the robot is within its own alliance zone (behind the
	 * starting line).
	 */
	public boolean isInAllianceZone() 
	{
		double x = getPose().getTranslation().getX();
		boolean isRed = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
		if (isRed) {
			return x > FieldConstants.LinesVertical.oppAllianceZone;
		} else {
			return x < FieldConstants.LinesVertical.allianceZone;
		}
	}

	public void setAligning(boolean aligning) 
	{
		this.aligning = aligning;
		if (!aligning) {
			thetaController.reset();
		}
	}

	public void setShooting(boolean shooting) 
	{
		this.shooting = shooting;
		if (!shooting) {
			thetaController.reset();
		}
	}

	public void setTargetHeading(double headingDeg) 
	{
		this.targetHeading = headingDeg;
	}


	// private boolean forwarding = false;
	// public void setForward(boolean a)
	// {
	// 	forwarding = a;
	// }

	/** Returns true if robot heading is within a certain error tolerance */
	public boolean isAligned() 
	{
		// double headingError = targetHeading - getPose().getRotation().getDegrees();
		// headingError = ((headingError + 180) % 360 + 360) % 360 - 180;
		// return Math.abs(headingError) <= 0.3;
		return Math.abs(getHeading() - targetHeading) <= 0.3;
	}

	/** Resets the drive encoders to currently read a position of 0. */
	public void resetEncoders() 
	{
		m_frontLeft.resetEncoders();
		m_rearLeft.resetEncoders();
		m_frontRight.resetEncoders();
		m_rearRight.resetEncoders();
	}

	/** Sets the current heading as the driver's forward direction. */
	public void zeroDriverHeading()
	{
		m_gyro.resetYaw();
	}

	/** Resets pose to origin and re-seeds Limelight IMU. */
	public void zeroPose(double heading) 
	{
		Pose2d pose = new Pose2d(0, 0, Rotation2d.fromDegrees(heading));

		// m_gyro.resetYaw();
		m_gyro.resetYaw();
		m_poseEstimator.resetRotation(pose.getRotation());
		m_poseEstimator.resetPosition(
			pose.getRotation(),
			new SwerveModulePosition[] {
				m_frontLeft.getPosition(),
				m_frontRight.getPosition(),
				m_rearLeft.getPosition(),
				m_rearRight.getPosition(),
			},
			pose);

		
		LimelightHelpers.SetRobotOrientation(LimelightConstants.kCamera, heading, 0, 0, 0, 0, 0);
		LimelightHelpers.SetIMUMode(LimelightConstants.kCamera, 1);

		// Switch back to fused mode after seeding
		CommandScheduler.getInstance().schedule(new WaitCommand(0.1)
			.andThen(new InstantCommand(() -> LimelightHelpers.SetIMUMode(LimelightConstants.kCamera, 4))));
	}

	/**
	 * Returns true if the pose is within the FRC field boundaries and not at the
	 * origin.
	 */
	private boolean isValidPose(Pose2d pose) 
	{
		double x = pose.getX();
		double y = pose.getY();
		// Reject poses at origin (default/uninitialized) or outside field bounds
		return x > 0.5 && x < 16.0 && y > 0.5 && y < 8.0;
	}


	public double getHeading()
	{
		return m_gyro.getAngle().in(Degree);
		// return m_gyro.getAngle();
	}

	private PIDController ac = new PIDController(0.08, 0, 0.005);
	
	/** 
	 * Autoaim for auton
	 * 
	 * @return calculated drive speed for autoalign
	 */
	public double calc()
	{
		ac.setTolerance(1);
		setAligning(true);
		return -ac.calculate(getHeading(), targetHeading);
	}

	/**
	 * Returns the turn rate of the robot.
	 *
	 * @return The turn rate of the robot, in degrees per second
	 */
	public double getTurnRate() {
		return (m_gyro.getAngularVel()[2].in(DegreesPerSecond)  * (DriveConstants.kGyroReversed ? -1.0 : 1.0));
	}

	double xyStdDev;

	StructArrayPublisher<SwerveModuleState> publisherModuleStates = NetworkTableInstance.getDefault()
		.getStructArrayTopic("Swerve Module States", SwerveModuleState.struct)
		.publish();
	StructArrayPublisher<SwerveModuleState> publisherExpectedModuleStates = NetworkTableInstance.getDefault()
		.getStructArrayTopic("Expected Swerve Module States", SwerveModuleState.struct)
		.publish();

	

	@Override
	public void periodic() {
		SmartDashboard.putNumber("Heading", getHeading());
		m_poseEstimator.update(
			m_gyro.getRotation2d(),
			new SwerveModulePosition[] {
				m_frontLeft.getPosition(),
				m_frontRight.getPosition(),
				m_rearLeft.getPosition(),
				m_rearRight.getPosition(),
			});
		
		LimelightHelpers.SetRobotOrientation(LimelightConstants.kCamera, getHeading(), 0, 0, 0, 0, 0);

		LimelightHelpers.Flush();

		double omegaRps = Units.degreesToRotations(getTurnRate());

		if (Math.abs(omegaRps) < 1) {
				var measurement = LimelightHelpers.getBotPoseEstimate_wpiBlue(LimelightConstants.kCamera);
				if (measurement != null&& measurement.tagCount > 0
					// && Double.isFinite(measurement.pose.getX()) && Double.isFinite(measurement.pose.getY())
					) 
				{
					xyStdDev = .7 * (1 + measurement.avgTagDist * .5);
					m_poseEstimator.setVisionMeasurementStdDevs(VecBuilder.fill(xyStdDev, xyStdDev, 9999999));
					m_poseEstimator.addVisionMeasurement(measurement.pose, measurement.timestampSeconds);
				}
			
		}


		var frontLLMeasurement = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight-a");
    		var leftLLMeasurement = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight-l");
    		var rightLLMeasurement = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight-r");
		if (Math.abs(omegaRps) < 1)
		{
			if (leftLLMeasurement != null && leftLLMeasurement.tagCount > 0) {
				xyStdDev = .7 * (1 + leftLLMeasurement.avgTagDist * .5);
				m_poseEstimator.setVisionMeasurementStdDevs(VecBuilder.fill(xyStdDev, xyStdDev, 9999999));
				m_poseEstimator.addVisionMeasurement(leftLLMeasurement.pose, leftLLMeasurement.timestampSeconds);
			}
			if (rightLLMeasurement != null && rightLLMeasurement.tagCount > 0) {
				xyStdDev = .7 * (1 + rightLLMeasurement.avgTagDist * .5);
				m_poseEstimator.setVisionMeasurementStdDevs(VecBuilder.fill(xyStdDev, xyStdDev, 9999999));
				m_poseEstimator.addVisionMeasurement(rightLLMeasurement.pose, rightLLMeasurement.timestampSeconds);
			}
			if (frontLLMeasurement != null && frontLLMeasurement.tagCount > 0) {
				xyStdDev = .7 * (1 + frontLLMeasurement.avgTagDist * .5);
				m_poseEstimator.setVisionMeasurementStdDevs(VecBuilder.fill(xyStdDev, xyStdDev, 9999999));
				m_poseEstimator.addVisionMeasurement(frontLLMeasurement.pose, frontLLMeasurement.timestampSeconds);
			}
		}

		// Publish per-camera IMU/gyro health to SmartDashboard for Elastic
		// for (String limelightName	 : LimelightConstants.kCameraNames) {
		// 	LimelightHelpers.IMUData imuData = LimelightHelpers.getIMUData(limelightName);
		// 	boolean hasGyro = Double.isFinite(imuData.gyroX)
		// 		&& Double.isFinite(imuData.gyroY)
		// 		&& Double.isFinite(imuData.gyroZ)
		// 		&& (imuData.gyroX != 0
		// 				|| imuData.gyroY != 0
		// 				|| imuData.gyroZ != 0
		// 				|| imuData.accelX != 0
		// 				|| imuData.accelY != 0
		// 				|| imuData.accelZ != 0);
		// 	SmartDashboard.putBoolean("Limelight/" + limelightName + "/IMU Connected", hasGyro);
		// }

		m_field2d.setRobotPose(getPose());

		if (Robot.isReal()) {
			publisherModuleStates.set(
				new SwerveModuleState[] {
					m_frontLeft.getState(),
					m_frontRight.getState(),
					m_rearLeft.getState(),
					m_rearRight.getState(),
				});
		} else {
		}
		SmartDashboard.putNumber("omegaRPS", omegaRps);

		setTargetHeading(0);
		// if(forwarding)
		// {
		// 	setTargetHeading(0);
		// }
		if(aligning)
		{
			alignRotSpeed = -thetaController.calculate(getHeading(),targetHeading);
		} else 
			alignRotSpeed = 0.0;
	}
}