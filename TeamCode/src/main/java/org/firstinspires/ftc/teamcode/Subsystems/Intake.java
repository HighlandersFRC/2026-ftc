package org.firstinspires.ftc.teamcode.Subsystems;

import static android.os.SystemClock.sleep;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {
    DcMotor intake;

    public void init(HardwareMap hardwareMap) {
        intake = hardwareMap.dcMotor.get("intake_motor");
    }

    public void intakeTime(double power, long time_milliseconds) {
        intake.setPower(-power);
        sleep(time_milliseconds);
        intake.setPower(0);
    }

    public void outtakeTime(double power, long time_milliseconds) {
        intake.setPower(power);
        sleep(time_milliseconds);
        intake.setPower(0);
    }

    public void intake(double power) {
        intake.setPower(-power);
    }

    public void outtake(double power) {
        intake.setPower(power);
    }

    public void stop() {
        intake.setPower(0);
    }

}
