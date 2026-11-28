package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.Odometry;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;

@TeleOp
public class Robot extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Drive drive = new Drive();
        Odometry odometry = new Odometry();
        Intake intake = new Intake();
        drive.init(hardwareMap, odometry);
        intake.init(hardwareMap);

        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.left_trigger_pressed) {
                intake.intake(1);
            }

            if (gamepad1.left_bumper) {
                intake.outtake(1);
            }

            else {
                intake.stop();
            }

            drive.fieldCentricDrive(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);

            telemetry.addData("Yaw", odometry.getYawMouse());
            telemetry.update();
        }
    }
}
