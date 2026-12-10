package org.firstinspires.ftc.teamcode.Subsystems.Indexer;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class IndexerIO extends SubsystemBase {

    private Servo indexer;

    public IndexerIO(String name) {
        super(name);
    }

    public void init(HardwareMap hardwareMap){
        indexer = hardwareMap.servo.get(Constants.InitInfo.Shooter.INDEXER_SERVO);
        indexer.setDirection(Servo.Direction.FORWARD);
    }

    public void runServo(double position) {
        indexer.setPosition(position);
    }

    @Override
    public void periodic() {super.periodic();}
}
