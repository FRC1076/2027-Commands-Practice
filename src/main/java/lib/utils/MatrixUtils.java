// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package lib.utils;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;

public final class MatrixUtils {
    private MatrixUtils() {
        throw new UnsupportedOperationException("This is a utility class!");
    }
    
    public static Vector<N3> poseToVector(Pose2d pose) {
        return VecBuilder.fill(pose.getX(), pose.getY(), pose.getRotation().getRadians());
    }

}
