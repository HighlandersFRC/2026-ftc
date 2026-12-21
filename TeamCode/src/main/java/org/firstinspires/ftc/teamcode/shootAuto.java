package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous
public class shootAuto extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException{

        DcMotor frontLeftMotor = hardwareMap.dcMotor.get("left_front");
        DcMotor frontRightMotor = hardwareMap.dcMotor.get("right_front");
        DcMotor backLeftMotor = hardwareMap.dcMotor.get("left_back");
        DcMotor backRightMotor = hardwareMap.dcMotor.get("right_back");
        DcMotor intake = hardwareMap.dcMotor.get("intake_motor");
        DcMotor feeder = hardwareMap.dcMotor.get("feeder_motor");
        DcMotor lShooter = hardwareMap.dcMotor.get("left_shooter");
        DcMotor rShooter = hardwareMap.dcMotor.get("right_shooter");
        waitForStart();
        while (opModeIsActive()){
            lShooter.setPower(1);
            rShooter.setPower(-1);

            sleep(1000);
            feeder.setPower(1);
            intake.setPower(-1);
            sleep(200);

            feeder.setPower(0);
            intake.setPower(0);
            sleep(900);

            feeder.setPower(1);
            intake.setPower(-1);
            sleep(500);

            feeder.setPower(0);
            intake.setPower(0);
            sleep(900);

            feeder.setPower(1);
            intake.setPower(-1);
            sleep(500);

            feeder.setPower(0);
            intake.setPower(0);
            sleep(900);

            feeder.setPower(1);
            intake.setPower(-1);
            sleep(500);
            lShooter.setPower(0);
            rShooter.setPower(0);
            feeder.setPower(0);
            intake.setPower(0);



            frontLeftMotor.setPower(0.55);
            frontRightMotor.setPower(0.5);
            backLeftMotor.setPower(-0.5);
            backRightMotor.setPower(-0.5);

            sleep(1000);

            frontLeftMotor.setPower(-0.55);
            frontRightMotor.setPower(0.5);
            backLeftMotor.setPower(-0.5);
            backRightMotor.setPower(-0.5);


            sleep(500);

            frontLeftMotor.setPower(0.55);
            frontRightMotor.setPower(0.5);
            backLeftMotor.setPower(-0.5);
            backRightMotor.setPower(0.5);

            sleep(300);


            frontLeftMotor.setPower(0);
            frontRightMotor.setPower(0);
            backLeftMotor.setPower(0);
            backRightMotor.setPower(0);
            break;

        }
    }
}

