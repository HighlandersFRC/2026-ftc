package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.DriveIO;
import org.firstinspires.ftc.teamcode.Subsystems.Indexer.Indexer;
import org.firstinspires.ftc.teamcode.Subsystems.Indexer.IndexerIO;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeIO;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.ShooterIO;
import org.firstinspires.ftc.teamcode.Subsystems.Superstate;
import org.firstinspires.ftc.teamcode.Subsystems.Superstructure;

@TeleOp
public class Robot extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        DriveIO driveIO = new DriveIO("Drive");
        LimelightHelpers limelightHelpers = new LimelightHelpers("LL");
        Drive drive = new Drive("drive", driveIO, limelightHelpers);

        IntakeIO intakeIO = new IntakeIO("Intake");
        Intake intake = new Intake("intake", intakeIO);

        ShooterIO shooterIO = new ShooterIO("Shooter");
        Shooter shooter = new Shooter("shooter", shooterIO);
        Indexer indexer = new Indexer("indexer", new IndexerIO("Indexer"));
        Superstructure superstructure = new Superstructure(
                "System", intake, shooter, indexer);
        superstructure.init(hardwareMap);
        drive.init(hardwareMap);
        limelightHelpers.init(hardwareMap);


        waitForStart();
        boolean autoAim = false;
        boolean xWasPressed = false;

        while(opModeIsActive()) {
            boolean xPressed = gamepad1.x;
            if (xPressed && !xWasPressed) autoAim = !autoAim;
            xWasPressed = xPressed;
          
            if (gamepad1.left_bumper) {
                superstructure.setWantedState(Superstate.INTAKE);
            } else if (gamepad1.right_trigger > 0) {
                superstructure.setWantedState(Superstate.SHOOT);
            } else if (gamepad1.right_bumper) {
                superstructure.setWantedState(Superstate.MANUAL_SHOOT);
            } else {
                superstructure.setWantedState(Superstate.DEFAULT);
            }

            superstructure.periodic();

            drive.teleopRobotCentric(gamepad1.right_stick_x, gamepad1.left_stick_x,
                   gamepad1.left_stick_y, autoAim || gamepad1.right_trigger > 0);

            drive.periodic();

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Shooter/Target RPM", shooter.getTargetRPM());
            packet.put("Shooter/RPM (master encoder)", shooter.getRPM());
            packet.put("Shooter/Ready", shooter.isReady());
            packet.put("Drive/Auto Aim", autoAim);
            packet.put("Drive/Target tx", limelightHelpers.getTx());
            FtcDashboard.getInstance().sendTelemetryPacket(packet);

        }
    }
}
