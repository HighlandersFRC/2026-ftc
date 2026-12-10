package org.firstinspires.ftc.teamcode.Subsystems.Indexer;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class IndexerIO extends SubsystemBase {
    private DcMotor motor;

    public IndexerIO(String name) {
        super(name);
    }

    public void init(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, Constants.InitInfo.Indexer.INDEXER_NAME);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setPowerPercent(double power) {
        motor.setPower(Math.max(-1.0, Math.min(1.0, power)));
    }
}
