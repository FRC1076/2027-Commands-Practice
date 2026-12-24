package first.robot.constants;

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
}
