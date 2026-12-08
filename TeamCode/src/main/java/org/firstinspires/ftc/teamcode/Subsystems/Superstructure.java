package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeState;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.ShooterState;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class Superstructure extends SubsystemBase {
    private final Intake intake;
    private final Shooter shooter;
    private Superstate wantedState = Superstate.IDLE;
    private Superstate systemState = Superstate.IDLE;

    private boolean isRed;

    public Superstructure (String name, boolean isRed, Intake intake, Shooter shooter) {
        super(name);
        this.intake = intake;
        this.shooter = shooter;
        this.isRed = isRed;
    }

    public void init(HardwareMap hardwareMap) {
        intake.init(hardwareMap);
        shooter.init(hardwareMap);
    }

    public void setWantedState(Superstate state) {
        wantedState = state;
    }



    @Override
    public void periodic() {
        systemState = wantedState;

        intake.periodic();
        shooter.periodic();
        switch (systemState) {
            case DEFAULT:
                intake.setWantedState(IntakeState.DEFAULT);
                shooter.setWantedState(ShooterState.DEFAULT);
                break;
            case IDLE:
                intake.setWantedState(IntakeState.IDLE);
                shooter.setWantedState(ShooterState.IDLE);
                break;
            case INTAKE:
                intake.setWantedState(IntakeState.INTAKE);
                shooter.setWantedState(ShooterState.DEFAULT);
                break;
            case OUTTAKE:
                intake.setWantedState(IntakeState.OUTTAKE);
                shooter.setWantedState(ShooterState.DEFAULT);
                break;
            case SHOOT:
                intake.setWantedState(IntakeState.DEFAULT);
                shooter.setWantedState(ShooterState.SHOOT);
               
                break;
            case MANUAL_SHOOT:
                intake.setWantedState(IntakeState.DEFAULT);
                shooter.setWantedState(ShooterState.SHOOT);
                break;
        }
    }

}
