package org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Tools.PID;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class ShooterIO extends SubsystemBase {
    private DcMotorEx master;
    private DcMotorEx slave;

    private final PID rpmPid = new PID(
            Constants.Shooter.PID_KP,
            Constants.Shooter.PID_KI,
            Constants.Shooter.PID_KD);
    private final ElapsedTime readyTimer = new ElapsedTime();

    private double targetRPM;
    private boolean ready = false;

    public ShooterIO(String name) {
        super(name);
    }

    public void init(HardwareMap hardwareMap) {
        master = hardwareMap.get(DcMotorEx.class, Constants.InitInfo.Shooter.MASTER_SHOOTER_NAME);
        slave = hardwareMap.get(DcMotorEx.class, Constants.InitInfo.Shooter.SLAVE_SHOOTER_NAME);

      
        master.setDirection(DcMotorSimple.Direction.FORWARD);
        slave.setDirection(DcMotorSimple.Direction.REVERSE);

        master.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        master.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        master.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        
        slave.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        slave.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

      
        targetRPM = Math.min(Constants.Shooter.SHOOTER_RPM, Constants.Shooter.MAX_RPM);
        rpmPid.setSetPoint(targetRPM);
        rpmPid.setMinOutput(-1.0);
        rpmPid.setMaxOutput(1.0);
    }

    
    public void shoot() {
        double currentRPM = getRPM();

        rpmPid.setPID(Constants.Shooter.PID_KP,
                Constants.Shooter.PID_KI,
                Constants.Shooter.PID_KD);

        double feedforward = Constants.Shooter.KS + Constants.Shooter.PID_KF * targetRPM;
        double feedback = rpmPid.updatePID(currentRPM);

        
        setPower(Range.clip(feedforward + feedback, 0, 1));
        updateReady(currentRPM);
    }

   
    public void setPowerPercent(double power) {
        ready = false;
        readyTimer.reset();
        rpmPid.setSetPoint(targetRPM); 
        setPower(Range.clip(power, 0, 1));
    }

    public void stop() {
        setPowerPercent(0);
    }

    public double getRPM() {
       
        double rpm = Math.abs(master.getVelocity()) * 60.0
                / Constants.Physical.GOBUILDA_MOTOR_TICKS_PER_REV
                / Constants.Shooter.MOTOR_TO_FLYWHEEL_GEAR_RATIO;
        Constants.Shooter.CURRENT_RPM = rpm; // dashboard telemetry
        return rpm;
    }

    public boolean isReady() { return ready; }
    public double getTargetRPM() { return targetRPM; }

    private void setPower(double power) {
        master.setPower(power);
        slave.setPower(power);
    }

    private void updateReady(double currentRPM) {
        boolean inTolerance = Math.abs(currentRPM - targetRPM) <= Constants.Shooter.RPM_TOLERANCE;
        if (!inTolerance) {
            readyTimer.reset();
        }
        ready = inTolerance && readyTimer.seconds() >= Constants.Shooter.READY_TIME_S;
    }
}