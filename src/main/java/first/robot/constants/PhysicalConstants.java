// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package first.robot.constants;

import static org.wpilib.units.Units.Degree;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;

import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;


public class PhysicalConstants {
    public static final Transform3d kBotRelativeTurretPose = new Transform3d(
        new Translation3d(Inches.of(-3), Inches.of(5.5), Inches.of(11.25)),
        new Rotation3d()
    );

    public static class VisionConstants {
        public static final Field kAprilTagFieldLayout = Field.loadField(Fields.FRC_2025_REEFSCAPE_WELDED);
        public static final int[] kHubTags = {
            2, 3, 4, 5, 8, 9, 10, 11, // Red Alliance
            18, 19, 20, 21, 24, 25, 26, 27 // Blue Alliance
        };

        public static class PhotonVision {
            public static final Vector<N3> kDefaultSingleTagStdDevs = VecBuilder.fill(1.5, 1.5, 1.5);
            public static final Vector<N3> kDefaultMultiTagStdDevs = VecBuilder.fill(0.75, 0.75, 0.75);
            public static final double kHubTagPriority = 2;

            public static enum PhotonConfig {
                FRONT_LEFT(
                    "FRONT_LEFT",
                    kDefaultSingleTagStdDevs,
                    kDefaultMultiTagStdDevs,
                    PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR,
                    PoseStrategy.PNP_DISTANCE_TRIG_SOLVE,
                    9.278, 12.916, 9.168,
                    0, 20, 50
                ),
                FRONT_RIGHT(
                    "FRONT_RIGHT",
                    kDefaultSingleTagStdDevs,
                    kDefaultMultiTagStdDevs,
                    PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR,
                    PoseStrategy.PNP_DISTANCE_TRIG_SOLVE,
                    9.278, -12.916, 9.168,
                    0, 20, -61
                ),
                REAR_RIGHT(
                    "REAR_RIGHT",
                    kDefaultSingleTagStdDevs,
                    kDefaultMultiTagStdDevs,
                    PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR,
                    PoseStrategy.PNP_DISTANCE_TRIG_SOLVE,
                    -10.722310, -13.231252, 5.748,
                    0, 20, -147
                ),
                REAR_LEFT(
                    "REAR_LEFT",
                    kDefaultSingleTagStdDevs,
                    kDefaultMultiTagStdDevs,
                    PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR,
                    PoseStrategy.PNP_DISTANCE_TRIG_SOLVE,
                    -10.71, 13.22, 11.83,
                    0, 20, 140
                );

                public final String name;
                public final Transform3d offset;
                public final Matrix<N3, N1> defaultSingleTagStdDevs;
                public final Matrix<N3, N1> defaultMultiTagStdDevs;
                public final PoseStrategy multiTagPoseStrategy;
                public final PoseStrategy singleTagPoseStrategy;
                private PhotonConfig(
                    String name, 
                    Matrix<N3, N1> defaultSingleTagStdDevs,
                    Matrix<N3, N1> defaultMultiTagStdDevs,
                    PoseStrategy multiTagPoseStrategy,
                    PoseStrategy singleTagPoseStrategy,
                    double xInch, double yInch, double zInch, 
                    double rollDeg, double pitchDeg, double yawDeg
                ) {
                    this.name = name;
                    this.offset = new Transform3d(
                        Inches.of(xInch),
                        Inches.of(yInch),
                        Inches.of(zInch),
                        new Rotation3d(
                            Degree.of(rollDeg),
                            Degree.of(pitchDeg),
                            Degree.of(yawDeg)
                        )
                    );
                    this.multiTagPoseStrategy = multiTagPoseStrategy;
                    this.singleTagPoseStrategy = singleTagPoseStrategy;
                    this.defaultMultiTagStdDevs = defaultMultiTagStdDevs;
                    this.defaultSingleTagStdDevs = defaultSingleTagStdDevs;
                }
            }
        }
    }

    public static class FieldConstants {
        // AprilTag related constants
        public static final int aprilTagCount = VisionConstants.kAprilTagFieldLayout.getTags().size();
        public static final double aprilTagWidth = Inches.of(6.5).in(Meters);

        // Field dimensions
        public static final double fieldLength = VisionConstants.kAprilTagFieldLayout.getFieldLength();
        public static final double fieldWidth = VisionConstants.kAprilTagFieldLayout.getFieldWidth();

        /**
         * Officially defined and relevant vertical lines found on the field (defined by X-axis offset)
         */
        public static class LinesVertical {
            public static final double center = fieldLength / 2.0;
        }

        /**
         * Officially defined and relevant horizontal lines found on the field (defined by Y-axis offset)
         *
         * <p>NOTE: The field element start and end are always left to right from the perspective of the
         * alliance station
         */
        public static class LinesHorizontal {
            public static final double center = fieldWidth / 2.0;
        }
    }
}