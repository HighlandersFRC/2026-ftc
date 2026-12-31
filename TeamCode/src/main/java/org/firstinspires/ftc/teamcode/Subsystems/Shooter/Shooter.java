
package org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.Drive;

import static org.firstinspires.ftc.teamcode.Tools.Constants.FLYWHEEL_GEAR_RATIO;
import static org.firstinspires.ftc.teamcode.Tools.Constants.MOTOR_TICKS_PER_REV;
import static org.firstinspires.ftc.teamcode.Tools.Constants.SHOOTER_LOOKUP;
import static org.firstinspires.ftc.teamcode.Tools.Constants.STABLE_DURATION_MS;
import static org.firstinspires.ftc.teamcode.Tools.Constants.VELOCITY_PID;
import static org.firstinspires.ftc.teamcode.Tools.Constants.TARGET_RPM;

public class Shooter extends Subsystem {

    private DcMotorEx lShooter;
    private DcMotorEx rShooter;

    private Drive drive;

    private long stableStartTime = 0;

    public Shooter(String name, Drive drive) {
        super(name);
        this.drive = drive;
    }

    public void init(HardwareMap hardwareMap) {

        lShooter = hardwareMap.get(DcMotorEx.class, "left_shooter");
        rShooter = hardwareMap.get(DcMotorEx.class, "right_shooter");

        lShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        VELOCITY_PID.setMinOutput(-1);
        VELOCITY_PID.setMaxOutput(1);

        VELOCITY_PID.reset();
    }

    public boolean isAtTargetVelocity() {
        return Math.abs(VELOCITY_PID.getSetPoint() - computeRPM()) < 250;
    }

    public boolean isAtTargetVelocityStable() {

        double error = Math.abs(VELOCITY_PID.getSetPoint() - computeRPM());

        if (error < 500) {

            if (stableStartTime == 0) {
                stableStartTime = System.currentTimeMillis();
            }

            return System.currentTimeMillis() - stableStartTime
                    >= STABLE_DURATION_MS;

        } else {

            stableStartTime = 0;
            return false;
        }
    }

    public double getTargetRPM() {
        return TARGET_RPM;
    }

    @Override
    public void periodic() {
        updateShooter();
    }

    public double computeRPM() {

        double leftVelocity = -lShooter.getVelocity();
        double rightVelocity = rShooter.getVelocity();

        double averageTicksPerSecond =
                (leftVelocity + rightVelocity) / 2.0;

        double motorRPS =
                averageTicksPerSecond / MOTOR_TICKS_PER_REV;

        return motorRPS * 60.0 / FLYWHEEL_GEAR_RATIO;
    }

    private void updateShooter() {

        VELOCITY_PID.updatePID(computeRPM());

        double power = VELOCITY_PID.getResult();

        lShooter.setPower(-power);
        rShooter.setPower(power);
    }

    public double setTargetRPMFromDistance(double distance) {

        double rpm = getRPMFromDistance(distance);

        TARGET_RPM = rpm;
        VELOCITY_PID.setSetPoint(rpm);

        stableStartTime = 0;

        return rpm;
    }

    public double interpolateRPM(
            double d1,
            double r1,
            double d2,
            double r2,
            double distance) {

        return (r2 - r1) * (distance - d1)
                / (d2 - d1) + r1;
    }

    public double getRPMFromDistance(double distance) {

        if (distance <= SHOOTER_LOOKUP[0][0]) {
            return SHOOTER_LOOKUP[0][1];
        }

        for (int i = 0; i < SHOOTER_LOOKUP.length - 1; i++) {

            if (SHOOTER_LOOKUP[i][0] <= distance
                    && SHOOTER_LOOKUP[i + 1][0] > distance) {

                return interpolateRPM(
                        SHOOTER_LOOKUP[i][0],
                        SHOOTER_LOOKUP[i][1],
                        SHOOTER_LOOKUP[i + 1][0],
                        SHOOTER_LOOKUP[i + 1][1],
                        distance
                );
            }
        }

        return SHOOTER_LOOKUP[SHOOTER_LOOKUP.length - 1][1];
    }
}
