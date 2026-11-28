package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp
public class drive extends LinearOpMode{

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotor frontleft = hardwareMap.dcMotor.get("left_front");
        DcMotor frontright = hardwareMap.dcMotor.get("right_front");
        DcMotor backleft = hardwareMap.dcMotor.get("left_back");
        DcMotor backright = hardwareMap.dcMotor.get("right_back");
        DcMotor intake = hardwareMap.dcMotor.get("intake_motor");

        waitForStart();

        if(isStopRequested()) return;

        while (opModeIsActive()){

            if (gamepad1.a){
                intake.setPower(1);
            } else if (gamepad1.b){
                intake.setPower(-1);
            } else {
                intake.setPower(0);
            }

            double y = gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x*1.1;
            double rx = -gamepad1.right_stick_x;



            double flp = (-y+x-rx);
            double blp = (-y+x+rx);
            double frp = (y+x-rx);
            double brp = (-y-x-rx);

            frontleft.setPower(flp);
            frontright.setPower(frp);
            backleft.setPower(blp);
            backright.setPower(brp);
        }
    }
}