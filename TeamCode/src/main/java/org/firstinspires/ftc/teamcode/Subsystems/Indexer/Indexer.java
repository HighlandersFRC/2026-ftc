package org.firstinspires.ftc.teamcode.Subsystems.Indexer;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

/** Controls when the indexer feeds a game piece into the shooter. */
public class Indexer extends SubsystemBase {
    private final IndexerIO io;
    private IndexerState wantedState = IndexerState.IDLE;

    public Indexer(String name, IndexerIO io) {
        super(name);
        this.io = io;
    }

    public void init(HardwareMap hardwareMap) {
        io.init(hardwareMap);
    }

    public void setWantedState(IndexerState state) {
        wantedState = state;
    }

    @Override
    public void periodic() {
        switch (wantedState) {
            case IDLE:
            case DEFAULT:
                io.setPowerPercent(0.0);
                break;
            case INTAKE:
                io.setPowerPercent(1.0);
                break;
            case OUTTAKE:
                io.setPowerPercent(-1.0);
                break;
        }
    }
}
