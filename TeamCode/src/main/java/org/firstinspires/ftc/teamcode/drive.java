package org.firstinspires.ftc.teamcode;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class drive extends LinearOpMode{

    @Override
    public void runOpMode() throws InterruptedException {
        SparkFunOTOS mouse;

        DcMotor frontleft = hardwareMap.dcMotor.get("left_front");
        DcMotor frontright = hardwareMap.dcMotor.get("right_front");
        DcMotor backleft = hardwareMap.dcMotor.get("left_back");
        DcMotor backright = hardwareMap.dcMotor.get("right_back");
        DcMotor intake = hardwareMap.dcMotor.get("intake_motor");
        DcMotor feeder = hardwareMap.dcMotor.get("feeder_motor");
        DcMotor lShooter = hardwareMap.dcMotor.get("left_shooter");
        DcMotor rShooter = hardwareMap.dcMotor.get("right_shooter");
        mouse = hardwareMap.get(SparkFunOTOS.class, "mouse");

        lShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        mouse.initialize();
        mouse.setAngularUnit(AngleUnit.DEGREES);

        waitForStart();

        if(isStopRequested()) return;

        while (opModeIsActive()){
            lShooter.getCurrentPosition();
            if (gamepad1.left_bumper){
                intake.setPower(1);
                feeder.setPower(-0.3);
            } else if (gamepad1.left_trigger > 0){
                intake.setPower(-1);
                feeder.setPower(0.3);
            } else {
                intake.setPower(0);
                feeder.setPower(0);
            }
            if (gamepad1.a){
                feeder.setPower(1);
                sleep(10);
                feeder.setPower(0);
            }

            if (gamepad1.right_bumper){
                lShooter.setPower(-0.85);
                rShooter.setPower(0.85);
                feeder.setPower(-0.3);
            } else if (gamepad1.right_trigger > 0){
                lShooter.setPower(0.85);
                rShooter.setPower(-0.85);
            } else {
                lShooter.setPower(0);
                rShooter.setPower(0);
            }

            double y = 0.75*gamepad1.left_stick_y;
            double x = 0.75*gamepad1.left_stick_x;
            double rx = 0.75*-gamepad1.right_stick_x;



            double flp = (-y+x-rx);
            double blp = (y+x+rx);
            double frp = (-y-x+rx);
            double brp = (y-x-rx);

            frontleft.setPower(flp);
            frontright.setPower(frp);
            backleft.setPower(blp);
            backright.setPower(brp);
        }
    }
}

