package org.firstinspires.ftc.teamcode.Subsystems.Drive;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class Peripherals extends SubsystemBase {
    private double fieldX;
    private double fieldY;
    private double theta;
    SparkFunOTOS mouse;

    public Peripherals(String name) {
        super(name);
    }

    public void init(HardwareMap hardwareMap) {

        mouse = hardwareMap.get(SparkFunOTOS.class, Constants.InitInfo.Drive.MOUSE_NAME);
        mouse.setLinearUnit(DistanceUnit.METER);
        mouse.setAngularUnit(AngleUnit.DEGREES);
        mouse.setOffset(Constants.Physical.MOUSE_SENSOR_MOUNTED_POSE);
        mouse.setLinearScalar(1.0);
        mouse.setAngularScalar(Constants.Physical.MOUSE_SENSOR_ANGULAR_SCALAR);
        configureMouseSensor();
    }

    public void configureMouseSensor() {
    mouse.calibrateImu();
    mouse.resetTracking();
    }

    public void resetOdometry(Pose2D newPose) {
        double linearScalar = getLinearScalar();
        mouse.setPosition(new SparkFunOTOS.Pose2D(
                newPose.getX(DistanceUnit.METER) / linearScalar,
                newPose.getY(DistanceUnit.METER) / linearScalar,
                newPose.getHeading(AngleUnit.DEGREES)));
        fieldX = newPose.getX(DistanceUnit.METER);
        fieldY = newPose.getY(DistanceUnit.METER);
        theta = newPose.getHeading(AngleUnit.DEGREES);
    }

    public void updateMouse() {
        SparkFunOTOS.Pose2D field = mouse.getPosition();
        double linearScalar = getLinearScalar();
        fieldX = field.x * linearScalar;
        fieldY = field.y * linearScalar;
        theta = field.h;
    }

    public Pose2D getPose() {
        return new Pose2D(DistanceUnit.METER, fieldX, fieldY, AngleUnit.DEGREES, theta);
    }

    public void fuseCameraOdometry(Pose2D cameraPose) {
        if (cameraPose == null) return;

        SparkFunOTOS.Pose2D otosPose = mouse.getPosition();

        double linearScalar = getLinearScalar();
        double otosX = otosPose.x * linearScalar;
        double otosY = otosPose.y * linearScalar;
        double otosHeading = otosPose.h;

        double cameraX = cameraPose.getX(DistanceUnit.METER);
        double cameraY = cameraPose.getY(DistanceUnit.METER);
        double cameraHeading = cameraPose.getHeading(AngleUnit.DEGREES);

        double dx = cameraX - otosX;
        double dy = cameraY - otosY;

        double distanceError = Math.hypot(dx, dy);

        double headingError =
                normalizeAngle(cameraHeading - otosHeading);

        if (distanceError > 0.5) return;
        if (Math.abs(headingError) > 30.0) return;

        final double POSITION_WEIGHT = 0.15;
        final double HEADING_WEIGHT = 0.15;

        double fusedX =
                otosX + dx * POSITION_WEIGHT;

        double fusedY =
                otosY + dy * POSITION_WEIGHT;

        double fusedHeading =
                otosHeading + headingError * HEADING_WEIGHT;

        fusedHeading = normalizeAngle(fusedHeading);

        mouse.setPosition(
                new SparkFunOTOS.Pose2D(
                        fusedX / linearScalar,
                        fusedY / linearScalar,
                        fusedHeading
                )
        );

        fieldX = fusedX;
        fieldY = fusedY;
        theta = fusedHeading;
    }

    private double normalizeAngle(double angle) {
        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle < -180.0) {
            angle += 360.0;
        }

        return angle;
    }

    public double getX() {
        return fieldX;
    }

    public double getY() {
        return fieldY;
    }

    public double getYaw() {
        return theta;
    }

    private double getLinearScalar() {
        double scalar = Constants.Physical.MOUSE_SENSOR_LINEAR_SCALAR;
        if (Double.isNaN(scalar) || Double.isInfinite(scalar) || scalar <= 0) {
            throw new IllegalStateException("MOUSE_SENSOR_LINEAR_SCALAR must be finite and positive");
        }
        return scalar;
    }

}
