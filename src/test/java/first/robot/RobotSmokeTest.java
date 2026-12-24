package first.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.Comparator;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Smoke test: starts the real Robot class in simulation ONCE, then enables every registered OpMode
 * in turn for five seconds (teleop first, then autonomous, then utility). Any exception thrown
 * during robot or OpMode construction, or from the periodic loops, fails the test.
 *
 * <p>Robot is only constructed once per JVM because AdvantageKit's Logger, the command Scheduler,
 * NetworkTables and similar singletons cannot be safely re-created between tests. All OpModes are
 * therefore covered in a single test by switching the simulated Driver Station selection mid-run.
 */
class RobotSmokeTest {
    private static final double SECONDS_PER_OPMODE = 5.0;
    private static final double SECONDS_DISABLED = 0.5;

    private volatile Robot robot;
    private Thread robotThread;
    private final AtomicReference<Throwable> robotError = new AtomicReference<>();
    private final Set<String> startedOpModes = ConcurrentHashMap.newKeySet();

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize(), "HAL failed to initialize");
        DriverStationSim.resetData();
    }

    @AfterEach
    void tearDown() throws InterruptedException {
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        if (robot != null) {
            robot.endCompetition();
        }
        if (robotThread != null) {
            robotThread.join(2000);
        }
        if (robot != null) {
            robot.close();
        }
        DriverStationSim.resetData();
        HAL.shutdown();
    }

    /** Selects the OpMode on the simulated DS, leaving the robot disabled. */
    private static void select(OpModeOption opMode) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setFmsAttached(false);
        DriverStationSim.setEnabled(false);
        DriverStationSim.setRobotMode(opMode.getMode());
        DriverStationSim.setOpMode(opMode.id);
        DriverStationSim.notifyNewData();
    }

    private static void enable() {
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    /** Fails if the robot has thrown or its main loop has exited. */
    private void assertRunning(String phase) {
        Throwable error = robotError.get();
        if (error != null) {
            throw new AssertionError("Robot threw an exception during " + phase, error);
        }
        assertTrue(robotThread.isAlive(), "Robot loop exited during " + phase);
    }

    /** Lets the robot run for the given time, failing fast if it crashes or its loop exits. */
    private void runFor(String phase, double seconds) throws InterruptedException {
        long end = System.nanoTime() + (long) (seconds * 1e9);
        while (System.nanoTime() < end) {
            assertRunning(phase);
            Thread.sleep(50);
        }
        assertRunning(phase);
    }

    @Test
    @Timeout(60)
    void everyOpModeRunsWithoutErrors() throws InterruptedException {
        // Run the robot's main loop on its own thread, the same way RobotBase.startRobot would.
        robotThread =
            new Thread(
                () -> {
                    try {
                        robot = new Robot();
                        robot.addOpModeStartListener((name, opMode) -> startedOpModes.add(name));
                        robot.startCompetition();
                    } catch (Throwable t) {
                        robotError.set(t);
                    }
                },
                "robot-main");
        robotThread.setUncaughtExceptionHandler((th, t) -> robotError.set(t));
        robotThread.start();

        // OpModes can't be selected until the robot program reports that it has started.
        while (!SimHooks.getProgramStarted()) {
            assertRunning("startup");
            Thread.sleep(50);
        }

        OpModeOption[] opModes = DriverStationSim.getOpModeOptions();
        Arrays.sort(
            opModes,
            Comparator.comparing((OpModeOption o) -> o.getMode() != RobotMode.TELEOPERATED)
                .thenComparing(o -> o.getMode())
                .thenComparing(o -> o.name));
        for (RobotMode mode : new RobotMode[] {RobotMode.TELEOPERATED, RobotMode.AUTONOMOUS}) {
            assertTrue(
                Arrays.stream(opModes).anyMatch(o -> o.getMode() == mode),
                "No " + mode + " OpMode is registered");
        }

        for (OpModeOption opMode : opModes) {
            select(opMode);
            runFor(opMode.name + " (disabled)", SECONDS_DISABLED);
            enable();
            runFor(opMode.name + " (enabled)", SECONDS_PER_OPMODE);
            // Without this, a selection that never took effect would pass silently.
            assertTrue(startedOpModes.contains(opMode.name), opMode.name + " never started");
        }
    }
}
