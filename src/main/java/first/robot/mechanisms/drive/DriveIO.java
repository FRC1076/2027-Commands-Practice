package first.robot.mechanisms.drive;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import first.robot.constants.DriveConstants;

import com.ctre.phoenix6.swerve.SwerveRequest;

public interface DriveIO {

    @AutoLog 
    public static class DriveIOInputs extends SwerveDriveState {
        public double[] odometryTimestamps = new double[] {};
        public ChassisVelocities[] odometryVelocities = new ChassisVelocities[] {};
        public Pose2d[] odometryPoses = new Pose2d[] {};
        public Rotation2d[] odometryHeadings = new Rotation2d[] {};

        public Rotation2d operatorForwardDirection = new Rotation2d();

        // Check to see if these are actually logged
        public void fromSwerveDriveState(SwerveDriveState stateIn) {
            this.Pose = stateIn.Pose;
            this.SuccessfulDaqs = stateIn.SuccessfulDaqs;
            this.FailedDaqs = stateIn.FailedDaqs;
            this.ModulePositions = stateIn.ModulePositions;
            this.Timestamp = stateIn.Timestamp;
            this.ModuleVelocities = stateIn.ModuleVelocities;
            this.ModuleTargets = stateIn.ModuleTargets;
            this.Velocity = stateIn.Velocity;
            this.RawHeading = stateIn.RawHeading;
            this.OdometryPeriod = stateIn.OdometryPeriod;
        }

        public DriveIOInputs() {
            super(DriveConstants.kNumModules);
        }
    }

    
    /**
     * A POD class for transfering data between the mechanism and IO layer
     * 
     * <br><br>
     * ModuleIOInputs logs drivePositionMeters, driveVelocityMetersPerSec, and turnPosition,
     * which are also logged by DriveIOInputs.
     */
    @AutoLog
    public static class ModuleIOInputs {
        public double drivePositionMeters = 0.0;
        public double driveVelocityMetersPerSec = 0.0;
        public double driveAppliedVolts = 0.0;
        public double driveStatorCurrentAmps = 0.0;

        public Rotation2d turnPosition = new Rotation2d();
        public double turnAppliedVolts = 0.0;
        public double turnStatorCurrentAmps = 0.0;

        public SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};
        public SwerveModuleVelocity[] odometryVelocities = new SwerveModuleVelocity[] {};
        public double[] odometryTimestamps = new double[] {};
    }

    /** UpdateInputs MUST be called before updateModuleInputs */
    public abstract void updateInputs(DriveIOInputs inputs);
    public abstract void acceptRequest(SwerveRequest request);
    public abstract void updateModuleInputs(ModuleIOInputs inputs, int moduleIndex);
    public abstract Translation2d[] getModuleLocations();
    public abstract void addVisionMeasurement(Pose2d poseEstimate, double timestampSeconds, Matrix<N3, N1> StdDevs);
    public abstract void resetPose(Pose2d pose);
    public abstract void resetHeading();
    public abstract void setAllianceRotation(Alliance alliance);
    public abstract void periodic();
    public abstract void setDriveStatorCurrentLimit(double currentLimit);
}
