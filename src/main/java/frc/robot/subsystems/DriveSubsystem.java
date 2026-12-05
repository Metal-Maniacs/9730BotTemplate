package frc.robot.subsystems;

import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.ADIS16470_IMU;
import edu.wpi.first.wpilibj.ADIS16470_IMU.IMUAxis;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.DriverStation;
import com.pathplanner.lib.auto.AutoBuilder;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.controllers.PPLTVController;
import com.pathplanner.lib.path.PathPlannerPath;

import frc.robot.Constants.DriveConstants;
import frc.robot.Swerve;

@SuppressWarnings("unused")
public class DriveSubsystem extends SubsystemBase {
	
	// I'm not sure if it's possible to use these in an array? Only one way to find out
	private Swerve m_FrontLeft = new Swerve(DriveConstants.kFrontLeftDrivingCanId, DriveConstants.kFrontLeftTurningCanId, 0);
	private Swerve m_FrontRight = new Swerve(DriveConstants.kFrontRightDrivingCanId, DriveConstants.kFrontRightTurningCanId, 0);
	private Swerve m_RearLeft = new Swerve(DriveConstants.kRearLeftDrivingCanId, DriveConstants.kRearLeftTurningCanId, 0);
	private Swerve m_RearRight = new Swerve(DriveConstants.kRearRightDrivingCanId, DriveConstants.kRearRightTurningCanId, 0);
	
	// This variable is an "array" of all the swerves. Useful for actions that need to be done on all four motors.
	private Swerve[] m_swerves = {m_FrontLeft, m_FrontRight, m_RearLeft, m_RearRight};
	
	// The ADIS16470 is a gyroscope, which we can use to get the rotation of the bot
	private final ADIS16470_IMU m_gyro = new ADIS16470_IMU();
	
	public DriveSubsystem() {
		for (Swerve swerve : m_swerves) {
			swerve.setDesiredState(new SwerveModuleState());
		}
	}
	// This method is used to control the swerve drive
	public void drive(double x, double y, double turn, double speed) {
		double xSpeed = x * DriveConstants.kMaxSpeedMetersPerSecond * speed;
		double ySpeed = y * DriveConstants.kMaxSpeedMetersPerSecond * speed;
		double rotationSpeed = DriveConstants.kMaxAngularSpeed * turn; // Should we factor speed into rotation?
		
		SwerveModuleState[] states = DriveConstants.kDriveKinematics.toSwerveModuleStates(new ChassisSpeeds(xSpeed, ySpeed, rotationSpeed));
		SwerveDriveKinematics.desaturateWheelSpeeds(states, DriveConstants.kMaxSpeedMetersPerSecond);
		
		// Todo: factor in angle from ADIS assuming that actually works
		for (int index = 0; index < 4; index++) {
			m_swerves[index].setDesiredState(states[index]);
		}
	}
	
	// Puts the wheels in an X formation
	public void setX() {
		
	}
	
	// Zeroes the heading of the robot.
	public void zeroHeading() {
		m_gyro.reset();
	}

	// Returns the "heading" in degrees, the angle offset of the gyroscope
	public double getHeading() {
		return -m_gyro.getAngle(IMUAxis.kZ);
	}
	
	@Override
	public void periodic() {}
}
