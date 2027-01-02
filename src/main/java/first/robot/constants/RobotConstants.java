package first.robot.constants;

import org.wpilib.driverstation.Alliance;
import org.wpilib.framework.RobotBase;

public class RobotConstants {
    public static final Mode simMode = Mode.SIM;
    public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

    public enum Mode {
        REAL,
        SIM,
        REPLAY
    }

    public static final String kVendorLoggingPath = "/home/systemcore/logs/";
    public static final boolean kEnableSignalLogger = true;

    public static final boolean kLogOdometry = true;

    public class ControllerConstants {
        public static final int kDriverControllerPort = 1;
    }

    public static class GameConstants {
        public static Alliance teamColor = Alliance.BLUE;
        public static AutonSides autonSide = AutonSides.Left;
        public static boolean rearRightCameraEnabledAuton = false; // Only set to true if running algae auton

        // Autonomous command is selected in getAutonomousCommand() in RobotContainer
        
        // States describing whether the auton is on the left or right side of the alliance
        public enum AutonSides {
            Left(false),
            Right(true);

            public final boolean isRightSide;

            private AutonSides (boolean isRightSide) {
                this.isRightSide = isRightSide;
            }
        }
    }
}
