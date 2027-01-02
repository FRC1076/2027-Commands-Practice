// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package first.robot.mechanisms.drive;

import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicInteger;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;

import first.robot.constants.DriveConstants;

import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public class DriveIOSim extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder, Pigeon2> implements DriveIO {

    private static class moduleSignalStruct {
        public StatusSignal<Voltage> turnAppliedVolts;
        public StatusSignal<Voltage> driveAppliedVolts;
        public StatusSignal<Current> turnStatorCurrent;
        public StatusSignal<Current> driveStatorCurrent;
    }

    @Override
    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds, Matrix<N3, N1> visionMeasurementStdDevs) {
        Logger.recordOutput("Drive/VisionPoseEstimate", visionRobotPoseMeters);
        Logger.recordOutput("Drive/VisionEstimateStdDevs", visionMeasurementStdDevs);
    }

    private moduleSignalStruct[] moduleSignals = new moduleSignalStruct[4];
    private ConcurrentLinkedQueue<SwerveDriveState> odometryCache = new ConcurrentLinkedQueue<>();
    private SwerveDriveState[] odomDrain;
    private int oldDaqs; //Number of successul daqs from previous main loop cycle
    protected AtomicInteger Daqs = new AtomicInteger(0);
    
    public DriveIOSim(SwerveDrivetrainConstants<?> drivetrainConstants, double odometryUpdateFrequency, SwerveModuleConstants<?, ?, ?>... moduleConstants){
        super(
            TalonFX::new,
            TalonFX::new,
            CANcoder::new,
            Pigeon2::new,
            drivetrainConstants,
            odometryUpdateFrequency,
            moduleConstants
        );
        super.registerTelemetry(
            (state) -> {
                odometryCache.offer(state);
                Daqs.incrementAndGet();
            }
        );

        super.setOperatorForwardDirection(MatchState.getAlliance().orElse(Alliance.BLUE));

        for (int i = 0; i < 4; i++){
            moduleSignalStruct sigStruct = new moduleSignalStruct();
            SwerveModule<TalonFX, TalonFX, CANcoder> module = getModule(i);
            sigStruct.driveAppliedVolts = module.getDriveMotor().getMotorVoltage(true);
            sigStruct.driveStatorCurrent = module.getDriveMotor().getStatorCurrent(true);
            sigStruct.turnAppliedVolts = module.getSteerMotor().getMotorVoltage(true);
            sigStruct.turnStatorCurrent = module.getSteerMotor().getStatorCurrent(true);
            moduleSignals[i] = sigStruct;
        }
    }

    public DriveIOSim(CommandSwerveDrivetrain constants){
        this (
            constants.DrivetrainConstants(), 
            DriveConstants.kOdometryUpdateFrequency,
            constants.FrontLeft(),
            constants.FrontRight(),
            constants.RearLeft(),
            constants.RearRight()
        );
    }

    private int drainCache(){
        oldDaqs = Daqs.getAndSet(0);
        odomDrain = new SwerveDriveState[oldDaqs];
        for (int i = 0; i < oldDaqs; i++){
            odomDrain[i] = odometryCache.poll();
        }
        return oldDaqs;
    }

    @Override
    public void updateInputs(DriveIOInputs inputs) {
        int drainSize = drainCache();
        inputs.fromSwerveDriveState(getState());
        inputs.odometryTimestamps = new double[drainSize];
        inputs.odometryHeadings = new Rotation2d[drainSize];
        inputs.odometryPoses = new Pose2d[drainSize];
        inputs.odometryVelocities = new ChassisVelocities[drainSize];
        inputs.operatorForwardDirection = getOperatorForwardDirection();
        for (int i = 0; i < drainSize; i++) {
            inputs.odometryTimestamps[i] = odomDrain[i].Timestamp;
            inputs.odometryHeadings[i] = odomDrain[i].RawHeading;
            inputs.odometryPoses[i] = odomDrain[i].Pose;
            inputs.odometryVelocities[i] = odomDrain[i].Velocity;
        }
    }

    @Override
    public void updateModuleInputs(ModuleIOInputs inputs, int moduleIndex) {
        SwerveModule<TalonFX, TalonFX, CANcoder> module = getModule(moduleIndex);
        moduleSignalStruct sigStruct = moduleSignals[moduleIndex];
        SwerveModulePosition position = module.getPosition(true);
        SwerveModuleVelocity velocity = module.getCurrentVelocity();

        inputs.drivePositionMeters = position.distance;
        inputs.driveVelocityMetersPerSec = velocity.velocity;
        inputs.driveAppliedVolts = sigStruct.driveAppliedVolts.getValueAsDouble();
        inputs.driveStatorCurrentAmps = sigStruct.driveStatorCurrent.getValueAsDouble();

        inputs.turnPosition = velocity.angle;
        inputs.turnAppliedVolts = sigStruct.turnAppliedVolts.getValueAsDouble();
        inputs.turnStatorCurrentAmps = sigStruct.turnStatorCurrent.getValueAsDouble();
    }

    @Override
    public void acceptRequest(SwerveRequest request){
        super.setControl(request);
    }

    @Override
    public void resetPose(Pose2d pose){
        super.resetPose(pose);
    }

    @Override
    public void resetHeading(){
        super.seedFieldCentric();
    }

    @Override
    public void setAllianceRotation(Alliance alliance){
        setOperatorForwardDirection(alliance);
    }

    @Override
    public void periodic(){
        updateSimState(0.02, 12);
    }

      /** Set the current limit for each drive motor. 
     * Stator current is the amount of current that is sent to the motor.
     * <p>
     * <b>WARNING:</b> This method is resource intensive. Do not call it every loop.
     * 
     * @param currentLimit The amount of current sent to each motor.
     */
    @Override
    public void setDriveStatorCurrentLimit(double currentLimit) {
        
        CurrentLimitsConfigs currentConfigs = new CurrentLimitsConfigs()
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(currentLimit);
            
        for (var module : getModules()) {
            module.getDriveMotor().getConfigurator().apply(currentConfigs);
        }
    }
}