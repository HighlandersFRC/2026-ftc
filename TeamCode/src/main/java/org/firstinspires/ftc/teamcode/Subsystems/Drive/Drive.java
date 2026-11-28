package org.firstinspires.ftc.teamcode.Subsystems.Drive;

import static android.os.SystemClock.sleep;

import static org.firstinspires.ftc.teamcode.Constants.Drive.BACK_LEFT_NAME;
import static org.firstinspires.ftc.teamcode.Constants.Drive.BACK_RIGHT_NAME;
import static org.firstinspires.ftc.teamcode.Constants.Drive.FRONT_LEFT_NAME;
import static org.firstinspires.ftc.teamcode.Constants.Drive.FRONT_RIGHT_NAME;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.MotionDetection;
import org.firstinspires.ftc.teamcode.Constants;

import java.util.Vector;

public class Drive {
    DcMotor frontLeftMotor, frontRightMotor, backLeftMotor, backRightMotor;
    double power;
    double distance;
    long time;
    Odometry odometry;

    public void init(HardwareMap hardwareMap, Odometry odometry) {
        frontLeftMotor = hardwareMap.dcMotor.get(FRONT_LEFT_NAME);
        frontRightMotor = hardwareMap.dcMotor.get(FRONT_RIGHT_NAME);
        backLeftMotor = hardwareMap.dcMotor.get(BACK_LEFT_NAME);
        backRightMotor = hardwareMap.dcMotor.get(BACK_RIGHT_NAME);

        frontLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        this.odometry = odometry;
        odometry.init(hardwareMap);
    }

    public void driveTime(double power, long time_milliseconds, direction_list direction) {
        this.power = power;
        this.time = time_milliseconds;

        if (direction == direction_list.FORWARD) {
            frontLeftMotor.setPower(power);
            frontRightMotor.setPower(-power);
            backLeftMotor.setPower(power);
            backRightMotor.setPower(power);
        }

        if (direction == direction_list.RIGHT) {
            frontLeftMotor.setPower(-power);
            frontRightMotor.setPower(power);
            backLeftMotor.setPower(power);
            backRightMotor.setPower(power);
        }

        if (direction == direction_list.LEFT) {
            frontLeftMotor.setPower(power);
            frontRightMotor.setPower(power);
            backLeftMotor.setPower(-power);
            backRightMotor.setPower(power);
        }

        if (direction == direction_list.BACKWARD) {
            frontLeftMotor.setPower(-power);
            frontRightMotor.setPower(power);
            backLeftMotor.setPower(-power);
            backRightMotor.setPower(-power);
        }

            sleep(time_milliseconds);

            frontLeftMotor.setPower(0);
            frontRightMotor.setPower(0);
            backLeftMotor.setPower(0);
            backRightMotor.setPower(0);
    }

    public void fieldCentricDrive(double oiLX, double oiLY, double oiRX) {
        double cos = Math.cos(odometry.getYawRadians());
        double sin = Math.sin(odometry.getYawRadians());

        double x = oiLX * cos + oiLY * sin;
        double y = -oiLX * sin + oiLY * cos;

        double frontLeft = y + x + oiRX;
        double backLeft = y - x + oiRX;
        double frontRight = y - x - oiRX;
        double backRight = y - x - oiRX;

        frontLeftMotor.setPower(frontLeft);
        frontRightMotor.setPower(frontRight);
        backLeftMotor.setPower(backLeft);
        backRightMotor.setPower(backRight);
    }


}
