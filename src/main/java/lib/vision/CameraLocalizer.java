// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package lib.vision;

import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;

import org.photonvision.PhotonPoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/** A generic interface for handling all camera objects */
public interface CameraLocalizer {

    public static record CommonPoseEstimate(
        Pose2d pose,
        double timestampSeconds,
        Matrix<N3, N1> stdDevs
    ) {}

    public abstract Optional<CommonPoseEstimate> getPoseEstimate();

    /** Returns an immutable list of all pose estimates. */
    public default List<CommonPoseEstimate> getAllPoseEstimates() {
        Optional<CommonPoseEstimate> latestResult = getPoseEstimate();

        if (latestResult.isPresent()) {
            return List.of(latestResult.get());
        }
        return List.of();
    }

    public abstract String getName();

    public default void addHeadingSupplier(Supplier<Rotation2d> heading) {}

    public default void setPoseStrategy(PhotonPoseEstimator.PoseStrategy strategy) {}

    public default void setFallbackPoseStrategy(PhotonPoseEstimator.PoseStrategy strategy) {}

    public default void log() {}
}
