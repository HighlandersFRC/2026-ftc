package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

public class Constants {
    public static class Drive {
        public static String FRONT_LEFT_NAME = "left_front";
        public static String FRONT_RIGHT_NAME = "right_front";
        public static String BACK_LEFT_NAME = "left_back";
        public static String BACK_RIGHT_NAME = "right_back";
        public static class Odometry {
            public static RevHubOrientationOnRobot CONTROL_HUB_ORIENTATION = new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.FORWARD, RevHubOrientationOnRobot.UsbFacingDirection.LEFT);
        }
    }
}
