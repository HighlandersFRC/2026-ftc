package org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class Shooter extends SubsystemBase {
    private final ShooterIO io;
    private ShooterState wantedState = ShooterState.IDLE;
    private ShooterState systemState = ShooterState.IDLE;

    public Shooter(String name, ShooterIO io) {
        super(name);
        this.io = io;
    }

    public void init(HardwareMap hardwareMap) {
        io.init(hardwareMap);
    }

    public void setWantedState(ShooterState state) {
        wantedState = state;
    }

    @Override
    public void periodic() {
        systemState = wantedState;
        switch (systemState) {
            case SHOOT:
                io.shoot();
                break;
            case MANUAL:
                io.setPowerPercent(Constants.Shooter.MANUAL_POWER);
                break;
            case IDLE:
            case DEFAULT:
            default:
                io.stop();
                break;
        }
    }

    public boolean isReady() {
        return io.isReady();
    }

    public double getTargetRPM() {
        return io.getTargetRPM();
    }

    public double getRPM() {
        return io.getRPM();
    }

    public ShooterState getSystemState() {
        return systemState;
    }
}