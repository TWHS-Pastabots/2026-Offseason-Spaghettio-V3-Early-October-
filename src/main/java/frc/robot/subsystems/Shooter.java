package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.encoder.SplineEncoder;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Configs;
import frc.robot.Constants.Ports;

public class Shooter extends SubsystemBase{
    private SparkMax shooterTopMotor = new SparkMax(Ports.shooterTop, MotorType.kBrushless);
    private SparkMax shooterFollowerMotor = new SparkMax(Ports.shooterFollower, MotorType.kBrushless);
    private SparkMax shooterFeederMotor = new SparkMax(Ports.shooterFeeder, MotorType.kBrushless);
    private SparkMax shooterPivotMotor = new SparkMax(Ports.shooterPivot, MotorType.kBrushless);
    
    private ArmFeedforward feedforward = new ArmFeedforward(0,.15,0);

    private SparkClosedLoopController controller = shooterPivotMotor.getClosedLoopController();

    private DigitalInput shooterBreakBeam = new DigitalInput(2);

    public Shooter()
    {
        shooterTopMotor.configure(Configs.EasySwerveModule.shooterTopConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        shooterFollowerMotor.configure(Configs.EasySwerveModule.shooterFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        shooterFeederMotor.configure(Configs.EasySwerveModule.shooterFeederConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);        
        shooterPivotMotor.configure(Configs.EasySwerveModule.shooterPivotConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public boolean isRingDetected() 
    {
        return !shooterBreakBeam.get(); 
    }

    public void launch()
    {
        shooterTopMotor.set(-1);
        shooterFollowerMotor.set(1);
    }

    public void reverseLaunch()
    {
        shooterTopMotor.set(0.5);
        shooterFollowerMotor.set(-0.5);
    }

    public void feedIn()
    {
        shooterFeederMotor.set(1);
    }

    public void feedOut()
    {
        shooterFeederMotor.set(-1);
    }

    public void stopShooter() 
    {
        shooterTopMotor.set(0);
        shooterFollowerMotor.set(0);
        shooterFeederMotor.set(0);
    }
    
    public void setShooter(double speed)
    {
        shooterTopMotor.set(speed);
        shooterFollowerMotor.set(speed * -1);
        shooterFeederMotor.set(speed);
    }

    public double down = 8.5;
	public double up = 2;
	public double setpoint = up;
    
    public void setSetpoint(double point){
        setpoint = point;
    }

    private void change()
	{
		if(setpoint == up)
			setpoint = down;
		else
			setpoint = up;
	}

    @Override
    public void periodic()
    {
		controller.setSetpoint(setpoint, ControlType.kPosition, ClosedLoopSlot.kSlot0, feedforward.calculate(Math.toRadians(shooterPivotMotor.getEncoder().getPosition()/2), 0));

		SmartDashboard.putNumber("Pivot Position", shooterPivotMotor.getEncoder().getPosition());

        SmartDashboard.putBoolean("Shooter Break Beam Tripped", isRingDetected());
    }


    /**
	 * Alternates between the up and down setpoints for the pivot
	 * 
	 * @return command to flip the pivot setpoints1
	 */
    public Command flip()
	{
		return new InstantCommand(()->change());
	}
    

    /**
	 * raises the low "intaking setpoint"
	 */
	public void upMore() 
	{
		setpoint += 5;
	}

    /**
	 * lowers the low "intaking setpoint"
	 */
	public void downMore() 
	{
		setpoint -= 5;
	}
}
