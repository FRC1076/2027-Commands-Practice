package first.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;

import first.robot.constants.RobotConstants;
import java.io.IOException;
import java.net.URISyntaxException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;

/** Initializes every class in first.robot.constants, so a bad static initializer fails the build. */
class ConstantsTest {
    @Test
    void allConstantsClassesInitialize()
            throws ClassNotFoundException, IOException, URISyntaxException {
        // Root of the compiled main classes, which keeps test classes out of the scan.
        Path root =
            Path.of(
                RobotConstants.class.getProtectionDomain().getCodeSource().getLocation().toURI());
        Path constantsDir = root.resolve("first/robot/constants");

        List<String> classNames;
        try (Stream<Path> files = Files.walk(constantsDir)) {
            classNames =
                files
                    .map(file -> root.relativize(file).toString())
                    .filter(name -> name.endsWith(".class"))
                    .map(name -> name.substring(0, name.length() - ".class".length()))
                    .map(name -> name.replace(root.getFileSystem().getSeparator(), "."))
                    .toList();
        }

        assertFalse(classNames.isEmpty(), "No constants classes found in " + constantsDir);
        for (String className : classNames) {
            Class.forName(className, true, RobotConstants.class.getClassLoader());
        }
    }
}
