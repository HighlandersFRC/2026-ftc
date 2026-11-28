package org.firstinspires.ftc.teamcode.Autos.Time;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.Odometry;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.direction_list;

@Autonomous
public class one_cycle_time extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Drive drive = new Drive();
        Odometry odometry = new Odometry();
        Intake shooter = new Intake();
        drive.init(hardwareMap, odometry);
        shooter.init(hardwareMap);

        waitForStart();
        while (opModeIsActive()) {
            shooter.intakeTime(0.5, 5000);
            drive.driveTime(0.4, 500, direction_list.FORWARD);
            break;
        }
    }
}
