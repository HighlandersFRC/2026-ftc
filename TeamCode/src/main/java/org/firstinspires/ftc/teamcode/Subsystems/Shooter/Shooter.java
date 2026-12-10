package org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class Shooter extends SubsystemBase {

    ShooterIO io;
    private ShooterState wantedState = ShooterState.IDLE;
    private ShooterState systemState = ShooterState.IDLE;
    public boolean downPositionReached = false;
    private boolean upPositionReached = false;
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
                downPositionReached = false;
                if (!upPositionReached) {
                    io.runMotors(-1.0);
                    upPositionReached = io.validateCatapult(Constants.Catapult.CATAPULT_MOTOR_UP);
                }
                if (upPositionReached) {
                    io.holdCatapult(
                            Constants.Catapult.CATAPULT_MOTOR_UP,
                            -Constants.Catapult.CATAPULT_HOLD_POWER
                    );
                }
                break;
            case LOAD:
                upPositionReached = false;

                if (!downPositionReached) {

                    double currentPosition = io.getMasterPos();

                    double target = Constants.Catapult.CATAPULT_MOTOR_DOWN;

                    double error = Math.abs(target - currentPosition);

                    double power = error > 10 ? 0.75 : 0.15;

                    io.runMotors(power);

                    downPositionReached = io.validateCatapult(
                            target
                    );
                }

                if (downPositionReached) {
                    io.holdCatapult(
                            Constants.Catapult.CATAPULT_MOTOR_DOWN,
                            Constants.Catapult.CATAPULT_HOLD_KP
                    );
                }
break;
        }

    }
}
