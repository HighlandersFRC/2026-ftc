
package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Subsystems.Indexer.Indexer;
import org.firstinspires.ftc.teamcode.Subsystems.Indexer.IndexerState;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeState;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.ShooterState;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class Superstructure extends SubsystemBase {

    private final Intake intake;
    private final Shooter shooter;
    private final Indexer indexer;

    private Superstate wantedState = Superstate.IDLE;
    private Superstate systemState = Superstate.IDLE;
    private long stateStartedNanos;
    private boolean shootWasPressed;

    private boolean isRed;

    public Superstructure(String name, boolean isRed, Intake intake, Shooter shooter, Indexer indexer) {
        super(name);
        this.intake = intake;
        this.shooter = shooter;
        this.indexer = indexer;
        this.isRed = isRed;
    }

    public void init(HardwareMap hardwareMap) {
        intake.init(hardwareMap);
        shooter.init(hardwareMap);
        indexer.init(hardwareMap);
    }

    public void setWantedState(Superstate state) {
        wantedState = state;
    }

    public Superstate getSystemState() {
        return systemState;
    }

    public boolean isAutoShotRunning() {
        return wantedState == Superstate.AUTO_LOAD || wantedState == Superstate.AUTO_FIRE
                || systemState == Superstate.AUTO_LOAD || systemState == Superstate.AUTO_FIRE;
    }

    public void updateTeleopControls(boolean shootPressed, boolean intakePressed, boolean manualShootPressed, boolean outtakePressed) {
        boolean shootTapped = shootPressed && !shootWasPressed;
        shootWasPressed = shootPressed;

        if (manualShootPressed) {
            setWantedState(Superstate.MANUAL_SHOOT);
        } else if (wantedState == Superstate.FIRE) {
            // The periodic state machine completes the firing stroke.
            return;
        } else if (wantedState == Superstate.LOAD) {
            // Keep loading until the driver taps again; don't wait on any sensor or timer.
            if (shootTapped) {
                setWantedState(Superstate.FIRE);
            }
        } else if (shootTapped) {
            setWantedState(Superstate.LOAD);
        } else if (outtakePressed) {
            setWantedState(Superstate.OUTTAKE);
        } else {
            setWantedState(intakePressed ? Superstate.INTAKE : Superstate.DEFAULT);
        }
    }

    @Override
    public void periodic() {
        long now = System.nanoTime();
        double elapsedSeconds = (now - stateStartedNanos) * 1e-9;

        if (systemState == wantedState) {
            if (systemState == Superstate.AUTO_LOAD
                    && elapsedSeconds >= Constants.Catapult.INTAKE_SHOOT_LOAD_SECONDS) {
                setWantedState(Superstate.AUTO_FIRE);
            } else if ((systemState == Superstate.FIRE || systemState == Superstate.AUTO_FIRE)
                    && elapsedSeconds >= Constants.Catapult.CATAPULT_FIRE_SECONDS) {
                setWantedState(Superstate.DEFAULT);
            }
        }

        if (systemState != wantedState) {
            systemState = wantedState;
            stateStartedNanos = now;
            elapsedSeconds = 0.0;
        }

        switch (systemState) {

            case DEFAULT:
                intake.setWantedState(IntakeState.DEFAULT);
                shooter.setWantedState(ShooterState.DEFAULT);
                indexer.setWantedState(IndexerState.DEFAULT);
                break;

            case IDLE:
                intake.setWantedState(IntakeState.IDLE);
                shooter.setWantedState(ShooterState.IDLE);
                indexer.setWantedState(IndexerState.IDLE);
                break;

            case INTAKE:
                intake.setWantedState(IntakeState.INTAKE);
                shooter.setWantedState(ShooterState.DEFAULT);
                indexer.setWantedState(IndexerState.HOLD);
                break;

            case OUTTAKE:
                intake.setWantedState(IntakeState.OUTTAKE);
                shooter.setWantedState(ShooterState.DEFAULT);
                indexer.setWantedState(IndexerState.DEFAULT);
                break;

            case LOAD:
                intake.setWantedState(IntakeState.INTAKE_HOLD);
                shooter.setWantedState(ShooterState.LOAD);
                indexer.setWantedState(IndexerState.LOAD);
                break;

            case FIRE:
                intake.setWantedState(IntakeState.INTAKE_HOLD);
                shooter.setWantedState(ShooterState.SHOOT);
                indexer.setWantedState(IndexerState.LOAD);
                break;

            case AUTO_LOAD:
                intake.setWantedState(IntakeState.DEFAULT);
                shooter.setWantedState(ShooterState.LOAD);
                indexer.setWantedState(IndexerState.LOAD);
                break;

            case AUTO_FIRE:
                intake.setWantedState(IntakeState.DEFAULT);
                shooter.setWantedState(ShooterState.SHOOT);
                indexer.setWantedState(IndexerState.LOAD);
                break;

            case SHOOT:
                intake.setWantedState(IntakeState.INTAKE_HOLD);
                indexer.setWantedState(IndexerState.LOAD);

                // Preserve autonomous's timed load and fire sequence.
                if (elapsedSeconds < Constants.Catapult.CATAPULT_LOAD_SECONDS) {
                    shooter.setWantedState(ShooterState.LOAD);
                } else if (elapsedSeconds < Constants.Catapult.CATAPULT_LOAD_SECONDS
                        + Constants.Catapult.CATAPULT_FIRE_SECONDS) {
                    shooter.setWantedState(ShooterState.SHOOT);
                } else {
                    shooter.setWantedState(ShooterState.DEFAULT);
                }

                break;

            case MANUAL_SHOOT:
                intake.setWantedState(IntakeState.DEFAULT);
                shooter.setWantedState(elapsedSeconds < Constants.Catapult.CATAPULT_FIRE_SECONDS
                        ? ShooterState.SHOOT : ShooterState.DEFAULT);
                indexer.setWantedState(IndexerState.LOAD);

                break;
        }

        // Run subsystem periodic methods after updating their states
        intake.periodic();
        shooter.periodic();
        indexer.periodic();
    }
}
