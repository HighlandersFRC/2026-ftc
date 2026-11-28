package org.firstinspires.ftc.teamcode.Autos.Distance;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.Odometry;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.direction_list;

public class OneMeterDistance extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Drive drive = new Drive();
        Odometry odometry = new Odometry();
        drive.init(hardwareMap, odometry);

        waitForStart();
        while (opModeIsActive()) {

        }
    }
}
