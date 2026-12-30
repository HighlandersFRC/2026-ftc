package org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class ShooterIO extends SubsystemBase {
    private DcMotorEx catapultMasterMotor;
    private DcMotorEx catapultSlaveMotor;
    public ShooterIO(String name) {
        super(name);
    }

    public void init(HardwareMap hardwareMap) {
        catapultMasterMotor = hardwareMap.get(DcMotorEx.class, Constants.InitInfo.Shooter.MASTER_CATAPULT_NAME);
        catapultMasterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        catapultMasterMotor.setDirection(DcMotorSimple.Direction.FORWARD);


        catapultSlaveMotor = hardwareMap.get(DcMotorEx.class, Constants.InitInfo.Shooter.SLAVE_CATAPULT_NAME);
        catapultSlaveMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        catapultSlaveMotor.setDirection(DcMotorSimple.Direction.REVERSE); // revesed from master
    }

    public void runMotors(double power) {
        double clampedPower = Math.max(-1.0, Math.min(1.0, power));
        catapultMasterMotor.setPower(clampedPower);
        catapultSlaveMotor.setPower(clampedPower);
    }

    public double[] motorCurrent() {
        return new double[]{catapultMasterMotor.getCurrent(CurrentUnit.AMPS), catapultSlaveMotor.getCurrent(CurrentUnit.AMPS)};
    }


    @Override
    public void periodic() {super.periodic();}
}
