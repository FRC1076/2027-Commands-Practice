// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package first.robot.mechanisms.drive;

import first.robot.constants.PhysicalConstants.FieldConstants;
import first.robot.mechanisms.Elastic;
import lib.vision.VisionLocalizationSystem;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentricFacingAngle;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;

public class DriveSubsystem implements Mechanism {
    private final DriveIO io;
    private final DriveIOInputsAutoLogged driveInputs = new DriveIOInputsAutoLogged();
    private final ModuleIOInputsAutoLogged frontLeftInputs = new ModuleIOInputsAutoLogged();
    private final ModuleIOInputsAutoLogged frontRightInputs = new ModuleIOInputsAutoLogged();
    private final ModuleIOInputsAutoLogged rearLeftInputs = new ModuleIOInputsAutoLogged();
    private final ModuleIOInputsAutoLogged rearRightInputs = new ModuleIOInputsAutoLogged();

    // private Boolean hasSetAlliance = false; // Wait until the driverstation had an alliance before setting it

    private boolean isAutoAligned = false;
    public final DriveCommandFactory CommandBuilder;
    private final VisionLocalizationSystem vision;
    private final Elastic elastic;

    public DriveSubsystem(DriveIO io, VisionLocalizationSystem vision, Elastic elastic) {
        this.io = io;
        this.vision = vision;
        this.elastic = elastic;

        vision.registerMeasurementConsumer(
            (poseEstimate, timestampSeconds, StdDevs) -> io.addVisionMeasurement(poseEstimate, timestampSeconds, StdDevs)
        );

       setAllianceRotation(elastic.getSelectedTeamColor());

        io.resetHeading();
        
        CommandBuilder = new DriveCommandFactory(this);   
    }

    // TODO: MAKE SURE TO CALL IN Robot.java
    public void periodic(){
        // updateModuleInputs and processInputs are only used for logging
        io.periodic(); //currently just for calling sim
        vision.update(); // TODO: change to updateAll() if desired
        io.updateInputs(driveInputs);
        io.updateModuleInputs(frontLeftInputs, 0);
        io.updateModuleInputs(frontRightInputs, 1);
        io.updateModuleInputs(rearLeftInputs, 2);
        io.updateModuleInputs(rearRightInputs, 3);
        Logger.processInputs("Drive", driveInputs);
        Logger.processInputs("Drive/FrontLeft", frontLeftInputs);
        Logger.processInputs("Drive/FrontRight", frontRightInputs);
        Logger.processInputs("Drive/RearLeft", rearLeftInputs);
        Logger.processInputs("Drive/RearRight", rearRightInputs);

         /*
            if(DriverStation.getAlliance().isPresent()){
                hasSetAlliance = true;
                if (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red) {
                    io.setAllianceRotation(Rotation2d.fromDegrees(180));
                } else {
                    io.setAllianceRotation(Rotation2d.fromDegrees(0));
                }
            } 
        }*/
        elastic.updateField(driveInputs.Pose); // Update the robot's pose on Elastic
    }


    // public void configureAutoBuilder() {
    //     try {
    //         AutoBuilder.configure(
    //             () -> elastic.getPathPlannerMirrored() 
    //                 ? this.getMirroredPose() 
    //                 : this.getPose(),
    //             (pose) -> {
    //                 if (elastic.getPathPlannerMirrored()) {
    //                     this.resetPoseMirrored(pose);
    //                 } else {
    //                     this.resetPose(pose);
    //                 }
    //             },
    //             () -> driveInputs.Speeds,
    //             (speeds, feedforwards) -> {
    //                 if (elastic.getPathPlannerMirrored()) {
    //                     driveCoMirrored(speeds);
    //                 } else {
    //                     driveCO(speeds);
    //                 }
    //             },
    //             new PPHolonomicDriveController(
    //                 // PID constants for translation
    //                 PathPlannerConstants.Control.transPID,
    //                 // PID constants for rotation
    //                 PathPlannerConstants.Control.rotPID
    //             ),
    //             RobotConfig.fromGUISettings(),
    //             () -> elastic.getSelectedTeamColor() == Alliance.Red,//DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
    //             this
    //         );

    //         elastic.buildAutoChooser();
    //     } catch (Exception ex) {
    //         DriverStationErrors.reportError("Failed to load PathPlanner config and configure AutoBuilder", ex.getStackTrace());
    //     }
    // }


    /** This method is not used in any command logic. It is only used for LEDs and Elastic */
    public boolean isAutoAligned() {
        return isAutoAligned;
    }

    public void clearAutoAlignedStatus() {
        isAutoAligned = false;
    }

    /** Swerve drive request with chassis-oriented chassisSpeeds */
    public void driveCO(ChassisVelocities velocities) {
        io.acceptRequest(new SwerveRequest.ApplyRobotVelocity().withVelocity(velocities));
    }

    /** Swerve drive request with chassis-orriented chassisSpeeds, but mirrors the speeds (used for mirroring paths in auton) */
    public void driveCoMirrored(ChassisVelocities velocities) {
        velocities.vy *= (-1);  
        velocities.omega *= (-1);
        io.acceptRequest(new SwerveRequest.ApplyRobotVelocity().withVelocity(velocities));
    }

    public double getVelocityMPS() {
        double velMPS = Math.sqrt(Math.pow(driveInputs.Velocity.vx,2.0) + Math.pow(driveInputs.Velocity.vy,2.0));
        return velMPS;
    }

    public double getAngularVelocityRadPerSec() {
        return driveInputs.Velocity.omega;
    }

    /** Swerve drive request with field-oriented chassisSpeeds */
    public void driveFO(ChassisVelocities velocities) {
        io.acceptRequest(new SwerveRequest.ApplyFieldVelocity().withVelocity(velocities).withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective));
    }
    
    //TODO: ADD DRIVE METHOD TO DRIVE WITH PATHPLANNER WHEELFORCE FEEDFORWARDS
    
    /** Swerve drive request with heading lock */
    public void driveFOHeadingLocked(double xMetersPerSecond, double yMetersPerSecond, Rotation2d targetDirection) {
        FieldCentricFacingAngle request = new FieldCentricFacingAngle()
        .withVelocityX(xMetersPerSecond)
        .withVelocityY(yMetersPerSecond)
        .withTargetDirection(targetDirection)
        .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective);
        request.HeadingController.setPID(3.5, 0, 0);
        request.HeadingController.enableContinuousInput(-Math.PI, Math.PI);
        io.acceptRequest(request);
    }

    /** Set swerveRequest */
    public void acceptRequest(SwerveRequest request) {
        io.acceptRequest(request);
    }

    /** Resets the pose of the robot */
    public void resetPose(Pose2d pose) {
        io.resetPose(pose);
    }

    /** Resets the pose of the robot, but mirrors the input Pose2d, while remaining on the same side of the field (used for mirroring paths in auton) */
    public void resetPoseMirrored(Pose2d pose) {
        Pose2d newPose = new Pose2d(
            pose.getX(),
            FieldConstants.fieldWidth - pose.getY(),
            pose.getRotation().unaryMinus());
        io.resetPose(newPose);
    }

    /** Makes the current heading of the robot the default zero degree heading
     * (Used if forward is the wrong direction)
     */
    public void resetHeading() {
        io.resetHeading();
    }

    /** Allows you to select which way is forward based on the alliance */
    public void setAllianceRotation(Alliance alliance) {
        io.setAllianceRotation(alliance);
    }


    /** Returns the pose of the robot, but mirrored */
    public Pose2d getMirroredPose() {
        Pose2d pose = new Pose2d(
            driveInputs.Pose.getX(),
            FieldConstants.fieldWidth - driveInputs.Pose.getY(),
            driveInputs.Pose.getRotation().unaryMinus());
        return pose;
    }


    // HINT: Use Ctrl+/ to quickly uncomment
    // TODO: make this work
    public class DriveCommandFactory {
        private final DriveSubsystem drive;

        private DriveCommandFactory(DriveSubsystem drive) {
            this.drive = drive;
        }

    //     // TODO: Uncomment when Pathplanner vendordep is available
    //     public Command pathfindToPose(Pose2d targetPose) {
    //         return AutoBuilder.pathfindToPose(
    //             targetPose,
    //             PathPlannerConstants.pathConstraints,
    //             0.0
    //         );
    //     }
    
    //     public Command followPath(PathPlannerPath path){
    //         return AutoBuilder.followPath(path);
    //     }

    //     public TeleopDriveCommand teleopDrive(DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier omegaSupplier) {
    //         return new TeleopDriveCommand(drive, xSupplier, ySupplier, omegaSupplier);
    //     }

    //     public Command directDriveToPose(Pose2d targetPose) {
    //         return Commands.parallel(
    //             new PPDriveToPose(drive, targetPose),
    //             Commands.sequence(
    //                 Commands.runOnce(() -> {isAutoAligned = false;}),
    //                 Commands.waitUntil(() -> {return targetPose.getTranslation().getDistance(drive.getPose().getTranslation()) < PathPlannerConstants.LEDpathToleranceMeters;}),
    //                 Commands.runOnce(() -> {isAutoAligned = true;})
    //             ));
            
    //         /*
    //         DirectDriveToPoseCommand directDriveToPoseCommand = new DirectDriveToPoseCommand(drive, targetPose);

    //         return Commands.parallel(
    //                 directDriveToPoseCommand,
    //                 Commands.sequence(
    //                     Commands.runOnce(() -> {isAutoAligned = false;}),
    //                     Commands.waitUntil(() -> {return targetPose.getTranslation().getDistance(drive.getPose().getTranslation()) < PathPlannerConstants.LEDpathToleranceMeters;}),
    //                     Commands.run(() -> {isAutoAligned = true;})
    //                 )

    //         ); */
    //     }

    //     public Command directDriveToPose(Pose2d targetPose, PathConstraints constraints) {
    //         return Commands.parallel(
    //             new PPDriveToPose(drive, targetPose, constraints, 0),
    //             Commands.sequence(
    //                 Commands.runOnce(() -> {isAutoAligned = false;}),
    //                 Commands.waitUntil(() -> {return targetPose.getTranslation().getDistance(drive.getPose().getTranslation()) < PathPlannerConstants.LEDpathToleranceMeters;}),
    //                 Commands.runOnce(() -> {isAutoAligned = true;})
    //             ));
    //     }
        
    //     public Command applySwerveRequest(Supplier<SwerveRequest> requestSupplier) {
    //         return run(() -> acceptRequest(requestSupplier.get()));
    //     }

    }
}