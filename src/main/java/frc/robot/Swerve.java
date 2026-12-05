package frc.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.RelativeEncoder;

import frc.robot.Constants;

// Right now this is heavily derivative of the old "MAXSwerveModule" file.

@SuppressWarnings("unused")
public class Swerve {
    private final SparkFlex m_drivingMotor;
    private final SparkMax m_turningMotor;
    
    private final RelativeEncoder m_drivingEncoder;
    private final AbsoluteEncoder m_turningEncoder;
    
    private final SparkClosedLoopController m_drivingCLC;
    private final SparkClosedLoopController m_turningCLC;
    
    private double m_angleOffset;
    private SwerveModuleState m_desiredState = new SwerveModuleState(0.0, new Rotation2d());
    
    public Swerve(int drivingCANId, int turningCANId, double angularOffset) {
        m_drivingMotor = new SparkFlex(drivingCANId, SparkLowLevel.MotorType.kBrushless);
        m_turningMotor = new SparkMax(turningCANId, MotorType.kBrushless);
        m_drivingEncoder = m_drivingMotor.getEncoder();
        m_turningEncoder = m_turningMotor.getAbsoluteEncoder();

        m_drivingCLC = m_drivingMotor.getClosedLoopController();
        m_turningCLC = m_turningMotor.getClosedLoopController();
        
        m_drivingMotor.configure(Constants.SwerveConstants.drivingConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        m_turningMotor.configure(Constants.SwerveConstants.turningConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        m_angleOffset = angularOffset;
        m_desiredState.angle = new Rotation2d(m_turningEncoder.getPosition());
        resetEncoder();
    }
    
    public SwerveModuleState getState() {
        return new SwerveModuleState(m_drivingEncoder.getVelocity(), new Rotation2d(m_turningEncoder.getPosition() - m_angleOffset));
    }
    
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(m_drivingEncoder.getPosition(), new Rotation2d(m_turningEncoder.getPosition() - m_angleOffset));
    }
    
    public void set(double speed) {
        m_drivingMotor.set(speed);
    }
    
    /**
    * Sets the desired state for the module.
    *
    * @param desiredState Desired state with speed and angle.
    */
    public void setDesiredState(SwerveModuleState desiredState) {
        // Apply angular offset to the desired state.
        SwerveModuleState correctedDesiredState = new SwerveModuleState();
        correctedDesiredState.speedMetersPerSecond = desiredState.speedMetersPerSecond;
        correctedDesiredState.angle = desiredState.angle.plus(Rotation2d.fromRadians(m_angleOffset));
        
        // Optimize the reference state to avoid spinning further than 90 degrees.
        correctedDesiredState.optimize(new Rotation2d(m_turningEncoder.getPosition()));
        
        // Command driving and turning SPARKS towards their respective setpoints.
        m_drivingCLC.setSetpoint(correctedDesiredState.speedMetersPerSecond, ControlType.kVelocity);
        m_turningCLC.setSetpoint(correctedDesiredState.angle.getRadians(), ControlType.kPosition);
        m_desiredState = correctedDesiredState;
    }
    
    public void resetEncoder() {
        m_drivingEncoder.setPosition(0);
    }
}