package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Subsystems.Indexer.Indexer;
import org.firstinspires.ftc.teamcode.Subsystems.Indexer.IndexerState;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeState;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.ShooterState;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

/** Coordinates drive aiming, flywheel speed control, and feeding from the intake. */
public class Superstructure extends SubsystemBase {
    private final Intake intake;
    private final Shooter shooter;
    private final Indexer indexer;
    private Superstate wantedState = Superstate.IDLE;

    public Superstructure(String name, Intake intake, Shooter shooter, Indexer indexer) {
        super(name);
        this.intake = intake;
        this.shooter = shooter;
        this.indexer = indexer;
    }

    public void init(HardwareMap hardwareMap) {
        intake.init(hardwareMap);
        shooter.init(hardwareMap);
        indexer.init(hardwareMap);
    }

    public void setWantedState(Superstate state) {
        wantedState = state;
    }

    @Override
    public void periodic() {
        indexer.setWantedState(IndexerState.DEFAULT);

        switch (wantedState) {
            case INTAKE:
                intake.setWantedState(IntakeState.INTAKE);
                shooter.setWantedState(ShooterState.DEFAULT);
                indexer.setWantedState(IndexerState.INTAKE);
                break;
            case OUTTAKE:
                intake.setWantedState(IntakeState.OUTTAKE);
                shooter.setWantedState(ShooterState.DEFAULT);
                indexer.setWantedState(IndexerState.OUTTAKE);
                break;
            case SHOOT:
            case MANUAL_SHOOT:
                shooter.setWantedState(ShooterState.SHOOT);
                intake.setWantedState(IntakeState.INTAKE);
                indexer.setWantedState(IndexerState.INTAKE);
                break;
            case DEFAULT:
            case IDLE:
            default:
                intake.setWantedState(wantedState == Superstate.IDLE
                        ? IntakeState.IDLE : IntakeState.DEFAULT);
                shooter.setWantedState(wantedState == Superstate.IDLE
                        ? ShooterState.IDLE : ShooterState.DEFAULT);
                if (wantedState == Superstate.IDLE) indexer.setWantedState(IndexerState.IDLE);
                break;
        }

        shooter.periodic();
        intake.periodic();
        indexer.periodic();
    }

}
