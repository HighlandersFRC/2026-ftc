package org.firstinspires.ftc.teamcode.Tools;


import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class Odometry {
    SparkFunOTOS mouse_sensor;

    public void init(HardwareMap hardwareMap) {
        mouse_sensor = hardwareMap.get(SparkFunOTOS.class, "mouse");
        mouse_sensor.initialize();
        mouse_sensor.setAngularUnit(AngleUnit.DEGREES);
    }

    public double getYawMouse() {
        return mouse_sensor.getPosition().h;
    }

    public double getYawRadians() {
        return Math.toRadians(mouse_sensor.getPosition().h);
    }
}

