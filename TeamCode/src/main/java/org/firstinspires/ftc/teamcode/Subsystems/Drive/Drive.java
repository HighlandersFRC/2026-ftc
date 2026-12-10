package org.firstinspires.ftc.teamcode.Subsystems.Drive;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.LimelightHelpers;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;
import org.firstinspires.ftc.teamcode.Tools.PID;
import org.firstinspires.ftc.teamcode.Tools.Vector;
import com.qualcomm.hardware.limelightvision.LLResult;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class Drive extends SubsystemBase {
    LimelightHelpers limelight;
    DriveIO io;

    private final PID forwardPID = new PID(0.0, 0, 0);
    private final PID strafePID = new PID(0.0, 0, 0);
    private final PID turnPID = new PID(0.045, 0, 0.01);
    private double smoothX, smoothY, smoothTurn;


    public Drive(String name, DriveIO driveIO, LimelightHelpers limelight) {
        super(name);
        this.limelight = limelight;
        io = driveIO;
    }

    public void init(HardwareMap hardwareMap) {
        io.init(hardwareMap);
        forwardPID.setSetPoint(1.0);
        strafePID.setSetPoint(0.0);
        turnPID.setSetPoint(0.0);
    }

    public void stopMotors() {
        io.setMotors(new Vector(0, 0), 0);
    }

    public void teleopRobotCentric(double turn, double strafe, double forward, boolean autoAim) {
        double x = smooth(strafe, smoothX); smoothX = x;
        double y = smooth(-forward, smoothY); smoothY = y;
        double r = smooth(turn, smoothTurn); smoothTurn = r;
        if (autoAim) {
            LLResult result = limelight.getResult();
            Pose3D pose = result == null ? null : result.getBotpose();
            if (pose == null) { stopMotors(); return; }
            double z = pose.getPosition().z;
            x = clip(strafePID.updatePID(pose.getPosition().x), -0.6, 0.6);
            y = clip(-forwardPID.updatePID(z), -0.8, 0.8);
            r = clip(turnPID.updatePID(result.getTx()), -0.5, 0.5);
        } else {
            r = -r;
        }
        io.setMotors(new Vector(x, y), r);
    }

    private static double smooth(double value, double previous) {
        double shaped = Math.copySign(0.35 * Math.abs(value) + 0.65 * Math.pow(Math.abs(value), 3), value);
        return previous + 0.35 * (shaped - previous);
    }

    private static double clip(double v, double min, double max) { return Math.max(min, Math.min(max, v)); }

    @Override
    public void periodic() {
    }
}
