package org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

public class ShooterIO extends SubsystemBase {
    DcMotor catapultMasterMotor;
    DcMotor catapultSlaveMotor;
    public ShooterIO(String name) {
        super(name);
    }

    public void init(HardwareMap hardwareMap) {
        catapultMasterMotor = hardwareMap.dcMotor.get(Constants.InitInfo.Shooter.MASTER_CATAPULT_NAME);
        catapultMasterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        catapultMasterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        catapultMasterMotor.setDirection(DcMotorSimple.Direction.FORWARD);


        catapultSlaveMotor = hardwareMap.dcMotor.get(Constants.InitInfo.Shooter.SLAVE_CATAPULT_NAME);
        catapultSlaveMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        catapultSlaveMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        catapultSlaveMotor.setDirection(DcMotorSimple.Direction.REVERSE); // revesed from master
    }

    public boolean validateCatapult() {
        boolean masterValidated = Constants.withinTolerance(catapultMasterMotor.getCurrentPosition(), Constants.Catapult.CATAPULT_MOTOR_UP, Constants.Catapult.CATAPULT_TOLERANCE);
        boolean slaveValidated =  Constants.withinTolerance(-catapultSlaveMotor.getCurrentPosition(), Constants.Catapult.CATAPULT_MOTOR_UP, Constants.Catapult.CATAPULT_TOLERANCE);

        return masterValidated && slaveValidated;
    }

    public void runCatapult(double targetPos) {
        double current_master_pos = catapultMasterMotor.getCurrentPosition();
        double master_result = Constants.Catapult.CATAPULT_TARGET_PID.calculate(current_master_pos, targetPos);

        double current_slave_pos = -catapultSlaveMotor.getCurrentPosition();
        double slave_result = Constants.Catapult.CATAPULT_TARGET_PID.calculate(current_slave_pos, targetPos);

        catapultMasterMotor.setPower(master_result);
        catapultSlaveMotor.setPower(slave_result);
    }


    @Override
    public void periodic() {super.periodic();}
}
