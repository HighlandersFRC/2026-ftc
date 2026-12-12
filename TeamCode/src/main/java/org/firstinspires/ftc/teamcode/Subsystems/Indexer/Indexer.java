package org.firstinspires.ftc.teamcode.Subsystems.Indexer;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class Indexer extends SubsystemBase {
    private IndexerState wantedState = IndexerState.IDLE;
    private IndexerState systemState = IndexerState.IDLE;
    private double position;
    IndexerIO io;

    public Indexer(String name, IndexerIO indexerIO) {
        super(name);
        io = indexerIO;
    }

    public void init(HardwareMap hardwareMap) {
        io.init(hardwareMap);
    }

    public void setWantedState(IndexerState state) {
        wantedState = state;
    }

    @Override
    public void periodic() {
        systemState = wantedState;

        switch (systemState) {
            case IDLE:
            case DEFAULT:
                position = 0.2;
                break;
            case HOLD:
                position = 0.2;
                break;
            case LOAD:
                position = 0.0;
                break;
        }
        io.runServo(position);
    }
}
