// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package lib.extendedcommands;

import java.util.Map;
import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;

public class CommandUtils {
    private CommandUtils() {
        throw new UnsupportedOperationException("This is a utility class!");
    }

    /** tells the robot to periodically run a runnable that is not associated with any particular subsystem */
    public static void makePeriodic(Runnable action, String name, boolean runWhenDisabled) {
        if (runWhenDisabled) {
            Scheduler.getDefault().addPeriodic(action);
        } else {
            Scheduler.getDefault().addPeriodic(() -> {
                if (RobotBase.isEnabled()) {
                    action.run();
                }
            });
        }
    }

    /** Tells the robot to wait the number of seconds specified by the supplier */
    public static Command waitSuppliedSeconds(DoubleSupplier secondsSupplier, String name) {
        return Command.noRequirements(coroutine -> {
            Timer timer = new Timer();
            timer.start();
            coroutine.waitUntil(() -> timer.hasElapsed(secondsSupplier.getAsDouble()));
        }).named(name);
    }

    /** Runs a command based on the selector */
    public static <K> Command selectWithFallbackCommand(Map<K, Command> commands, Command fallback, Supplier<? extends K> selector, String name) {
        Objects.requireNonNull(commands);
        Objects.requireNonNull(fallback);
        Objects.requireNonNull(selector);
        
        return Command.noRequirements(coroutine -> {
            Command selected = commands.getOrDefault(selector, fallback);
            coroutine.await(selected);
        }).named(name);
    }

    /** Runs a command based on the selector */
    public static <K> Command selectWithFallbackCommandLazy(Map<K, Supplier<Command>> commands, Supplier<Command> fallback, Supplier<? extends K> selector, String name) {
        Objects.requireNonNull(commands);
        Objects.requireNonNull(fallback);
        Objects.requireNonNull(selector);
        
        return Command.noRequirements(coroutine -> {
            Supplier<Command> selected = commands.getOrDefault(selector.get(), fallback);
            coroutine.await(selected.get());
        }).named(name);
    }
}
