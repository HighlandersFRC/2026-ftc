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
        catapultMasterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        catapultMasterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        catapultMasterMotor.setDirection(DcMotorSimple.Direction.FORWARD);


        catapultSlaveMotor = hardwareMap.get(DcMotorEx.class, Constants.InitInfo.Shooter.SLAVE_CATAPULT_NAME);
        catapultSlaveMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        catapultSlaveMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        catapultSlaveMotor.setDirection(DcMotorSimple.Direction.REVERSE); // revesed from master
    }

    public boolean validateCatapult(double position) {
        boolean masterValidated = Constants.withinTolerance(catapultMasterMotor.getCurrentPosition(), position, Constants.Catapult.CATAPULT_TOLERANCE);
        boolean slaveValidated =  Constants.withinTolerance(catapultSlaveMotor.getCurrentPosition(), position, Constants.Catapult.CATAPULT_TOLERANCE);

        return masterValidated && slaveValidated;
    }

    public void runCatapult(double targetPos) {
        double current_master_pos = catapultMasterMotor.getCurrentPosition();
        double master_result = Constants.Catapult.CATAPULT_TARGET_PID.calculate(current_master_pos, targetPos);

        double current_slave_pos = catapultSlaveMotor.getCurrentPosition();
        double slave_result = Constants.Catapult.CATAPULT_TARGET_PID.calculate(current_slave_pos, targetPos);

        catapultMasterMotor.setPower(master_result);
        catapultSlaveMotor.setPower(slave_result);
    }

    public void holdCatapult(double targetPos, double holdPower) {
        double masterError = targetPos - catapultMasterMotor.getCurrentPosition();
        double slaveError = targetPos - catapultSlaveMotor.getCurrentPosition();

        double masterPower = holdPower
                + Constants.Catapult.CATAPULT_HOLD_KP * masterError;
        double slavePower = holdPower
                + Constants.Catapult.CATAPULT_HOLD_KP * slaveError;

        catapultMasterMotor.setPower(clampMotorPower(masterPower));
        catapultSlaveMotor.setPower(clampMotorPower(slavePower));
    }

    private double clampMotorPower(double power) {
        return Math.max(-1.0, Math.min(1.0, power));
    }

    public void runMotors(double power) {
        catapultMasterMotor.setPower(power);
        catapultSlaveMotor.setPower(power);
    }

    public double[] motorCurrent() {
        return new double[]{catapultMasterMotor.getCurrent(CurrentUnit.AMPS), catapultSlaveMotor.getCurrent(CurrentUnit.AMPS)};
    }


    public double getMasterPos() {
        return catapultMasterMotor.getCurrentPosition();
    }

    public double getSlavePos() {
        return catapultSlaveMotor.getCurrentPosition();
    }

    @Override
    public void periodic() {super.periodic();}
}
