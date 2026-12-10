package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

public class Constants {

    public static class InitInfo {
        public static class Drive {
            public static final String FRONT_RIGHT_NAME = "right_front";
            public static final String FRONT_LEFT_NAME = "left_front";
            public static final String BACK_RIGHT_NAME = "right_back";
            public static final String BACK_LEFT_NAME = "left_back";
        }

        public static class Shooter {
            public static final String MASTER_SHOOTER_NAME = "left_shooter";
            public static final String SLAVE_SHOOTER_NAME = "right_shooter";
            public static final String LIMELIGHT_NAME_TAG_DETECTION = "limelight";
        }
        public static class Intake {
            public static final String INTAKE_NAME = "intake_motor";
        }

        public static class Indexer {
            public static final String INDEXER_NAME = "feeder_motor";
        }


    }

    public static class Physical {
       public static final double GOBUILDA_MOTOR_TICKS_PER_REV = 28.0;
    }

    @Config
    public static class Shooter {
        public static double SHOOTER_RPM = 4058.5;
        public static double MANUAL_POWER = 0.95;
        public static double KS = 0.0;
        public static double READY_TIME_S = 0.20;
        // Live current RPM is exposed beside the RPM target for plotting.
        public static double CURRENT_RPM;
        public static double RPM_TOLERANCE = 75.0;
        public static double PID_KP = 0.00008;
        public static double PID_KI = 0.000003;
        public static double PID_KD = 0.000001;
        public static double PID_KF = 0.00016;
        public static double MAX_RPM = 6000.0;
        public static double MOTOR_TO_FLYWHEEL_GEAR_RATIO = 1.0;
    }

    @Config
    public static class Drive {
        public static int LIMELIGHT_APRILTAG_PIPELINE = 0;

    }




}
