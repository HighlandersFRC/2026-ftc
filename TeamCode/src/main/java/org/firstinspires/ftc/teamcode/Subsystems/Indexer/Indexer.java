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
                // Not needed but just in case for future
                break;
            case HOLD:
                position = Constants.Catapult.INDEXER_HOLD_POSITION;
                break;
            case LOAD:
                position = Constants.Catapult.INDEXER_LOAD_POSITION;
                break;
        }
        io.runServo(position);
    }
}
