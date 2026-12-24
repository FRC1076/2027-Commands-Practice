// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Seconds;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.framework.RobotBase;

import com.ctre.phoenix6.SignalLogger;

import first.robot.constants.DriverConstants;
import first.robot.constants.RobotConstants;
import first.robot.constants.RobotConstants.Mode;
import first.robot.mechanisms.ExampleMechanism;

public class Robot extends LoggedOpModeRobot {
    @AutoLogOutput(key = "Scheduler")
    private final Scheduler scheduler;

    final ExampleMechanism exampleMechanism;
    final CommandGamepad exampleController;

    public Robot() {
        // Record metadata
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        Logger.recordMetadata(
            "GitDirty",
            switch (BuildConstants.DIRTY) {
                case 0 -> "All changes committed";
                case 1 -> "Uncommitted changes";
                default -> "Unknown";
            }
        );

        // Set up data receivers & replay source
        if (RobotConstants.currentMode == Mode.REAL) {
            // Running on a real robot, log to a USB stick ("/U/logs")
            Logger.addDataReceiver(new WPILOGWriter());
            Logger.addDataReceiver(new NT4Publisher());
            Logger.setVendorLogDirectory("/home/systemcore/logs/");
        } else if (RobotConstants.currentMode == Mode.SIM) {
            // Running a physics simulator, log to NT
            Logger.addDataReceiver(new NT4Publisher());
        } else if (RobotConstants.currentMode == Mode.REPLAY) {
            // Replaying a log, set up replay source
            setUseTiming(false); // Run as fast as possible
            String logPath = LogFileUtil.findReplayLog();
            Logger.setReplaySource(new WPILOGReader(logPath));
            Logger.addDataReceiver(
                new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")).withNoCompression());
        }

        // Enable vendor log capturing from a temporary staging directory
        // We recommend staging vendor logs on the internal storage even
        // when using a USB drive (vendor logs do not persist after capture)
        Logger.setVendorLogDirectory(RobotConstants.kVendorLoggingPath);

        // Start AdvantageKit logger
        Logger.start();
        
        // CTRE Logging
        SignalLogger.setPath(RobotConstants.kVendorLoggingPath);
        if (RobotConstants.kEnableSignalLogger) {
            SignalLogger.start();
        } else {
            SignalLogger.enableAutoLogging(false);
        }

        // START OF REGULAR ROBOT CODE
        scheduler = Scheduler.getDefault();

        exampleMechanism = new ExampleMechanism();
        exampleController = new CommandGamepad(DriverConstants.DRIVER_CONTROLLER_PORT);

        new Trigger(() -> RobotBase.isEnabled()).debounce(Seconds.of(1)).whileTrue(exampleMechanism.exampleCommand());
    }

    @Override
    public void robotPeriodic() {
        scheduler.run();
    }
}
