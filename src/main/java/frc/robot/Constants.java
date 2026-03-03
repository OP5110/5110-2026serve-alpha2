package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

public final class Constants {

    private Constants() {}

    public static final class CanBus {
        public static final String RIO = "rio";

        private CanBus() {}
    }

    public static final class CanIds {
        public static final int INTAKE_ROLLER = 14;
        public static final int INTAKE_ARM = 15;
        public static final int CONVEYOR = 16;
        public static final int SHOOTER_FLYWHEEL = 17;
        public static final int CLIMBER_MOTOR = 18;

        public static final int PIGEON2 = 13;

        public static final int FRONT_LEFT_DRIVE = 5;
        public static final int FRONT_LEFT_STEER = 4;
        public static final int FRONT_LEFT_ENCODER = 6;

        public static final int FRONT_RIGHT_DRIVE = 8;
        public static final int FRONT_RIGHT_STEER = 7;
        public static final int FRONT_RIGHT_ENCODER = 9;

        public static final int BACK_LEFT_DRIVE = 2;
        public static final int BACK_LEFT_STEER = 1;
        public static final int BACK_LEFT_ENCODER = 3;

        public static final int BACK_RIGHT_DRIVE = 11;
        public static final int BACK_RIGHT_STEER = 10;
        public static final int BACK_RIGHT_ENCODER = 12;

        private CanIds() {}
    }

    public static final class PwmPorts {
        public static final int BLINKIN = 1;
        public static final int CLIMBER_LATCH_SERVO = 2;

        private PwmPorts() {}
    }

    public static final class Climber {
        // Conservative starter values for servo tuning on-robot.
        public static final double LATCH_ENGAGED_POSITION = 0.10;
        public static final double LATCH_DISENGAGED_POSITION = 0.20;
        public static final double LATCH_RELEASE_DELAY_SEC = 0.20;

        private Climber() {}
    }

    public static final class Vision {
        public static final class Front {
            public static final String LIMELIGHT_NAME = "limelight";

            private Front() {}
        }

        public static final class Climb {
            public static final String LIMELIGHT_NAME = "limelight-climb";
            public static final int BLUE_PIPELINE_INDEX = 0;
            public static final int RED_PIPELINE_INDEX = 1;
            // Tune these to match the climb camera mount and 2x4 target location.
            public static final double CAMERA_HEIGHT_METERS = 0.50;
            public static final double TARGET_HEIGHT_METERS = 1.00;
            public static final double CAMERA_PITCH_DEGREES = 0.0;
            public static final double TARGET_DISTANCE_METERS = 0.60;

            private Climb() {}
        }

        private Vision() {}
    }

    public static final class RobotContainer {
        public static final double MAX_SPEED = 4.5;
        public static final double MAX_ROT = 6.0;
        public static final double DEADBAND = 0.10;
        public static final double CLIMBER_MAX_OUTPUT = 0.6;
        public static final double INTAKE_ARM_MANUAL_SCALE = 0.25;
        public static final double INTAKE_ARM_TOP_POSITION_DEG = 5.0;
        public static final double INTAKE_ARM_BOTTOM_POSITION_DEG = 0.0;
        public static final double TRIGGER_DEADBAND = 0.05;
        public static final double TEST_SHOOT_RPM = 4200.0;
        public static final double SHOOT_CONVEYOR_PERCENT = 0.55;
        public static final double FUEL_HUB_ALIGN_TIMEOUT_SEC = 1.5;

        public static final Pose2d BLUE_OUTPOST =
            new Pose2d(4.5, 3.0, new Rotation2d());
        public static final Pose2d RED_OUTPOST =
            new Pose2d(12.0, 3.0, Rotation2d.fromDegrees(180));

        private RobotContainer() {}
    }
}
