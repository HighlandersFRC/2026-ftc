package org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class Shooter extends SubsystemBase {

    private final ShooterIO io;
    private ShooterState wantedState = ShooterState.IDLE;
    private ShooterState systemState = ShooterState.IDLE;

    public Shooter(String name, ShooterIO shooterIO) {
        super(name);
        io = shooterIO;
    }

    public void setWantedState(ShooterState state) {
        wantedState = state;
    }

    public void init(HardwareMap hardwareMap) {
        io.init(hardwareMap);
    }

    @Override
    public void periodic() {
        systemState = wantedState;

        switch (systemState) {
            case IDLE:
            case DEFAULT:
                io.runMotors(0.0);
                break;
            case SHOOT:
                io.runMotors(Constants.Catapult.CATAPULT_FIRE_POWER);
                break;
            case LOAD:
                io.runMotors(Constants.Catapult.CATAPULT_LOAD_POWER);
                break;
        }

    }
}
