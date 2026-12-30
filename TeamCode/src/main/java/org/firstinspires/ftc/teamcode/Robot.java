
package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.DriveIO;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.Peripherals;
import org.firstinspires.ftc.teamcode.Subsystems.Indexer.Indexer;
import org.firstinspires.ftc.teamcode.Subsystems.Indexer.IndexerIO;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeIO;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.ShooterIO;
import org.firstinspires.ftc.teamcode.Subsystems.Superstructure;

@TeleOp
public class Robot extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {

        DriveIO driveIO = new DriveIO("Drive");
        Peripherals peripherals = new Peripherals("Mouse");
        LimelightHelpers limelightHelpers = new LimelightHelpers("LL");
        Drive drive = new Drive("drive", driveIO, peripherals, limelightHelpers);

        IntakeIO intakeIO = new IntakeIO("Intake");
        Intake intake = new Intake("intake", intakeIO);

        ShooterIO shooterIO = new ShooterIO("Shooter");
        Shooter shooter = new Shooter("shooter", shooterIO);

        IndexerIO indexerIO = new IndexerIO("Indexer");
        Indexer indexer = new Indexer("indexer", indexerIO);

        Superstructure superstructure = new Superstructure("System", false, intake, shooter, indexer);

        superstructure.init(hardwareMap);
        drive.init(hardwareMap);

        waitForStart();

        boolean optionsWasPressed = false;

        while (opModeIsActive()) {
            superstructure.updateTeleopControls(
                    gamepad1.left_trigger > 0.5,
                    gamepad1.right_trigger > 0.5,
                    gamepad1.left_bumper,
                    gamepad1.right_bumper
            );
            superstructure.periodic();

            drive.teleopFieldCentric(
                    gamepad1.right_stick_x,
                    gamepad1.left_stick_x,
                    gamepad1.left_stick_y,
                    true
            );

            boolean optionsPressed = gamepad1.options;

            if (optionsPressed && !optionsWasPressed) {
                peripherals.configureMouseSensor();
            }

            optionsWasPressed = optionsPressed;

            drive.periodic();

            TelemetryPacket packet = new TelemetryPacket();

            double[] shooterCurrent = shooterIO.motorCurrent();
            packet.put("Shooter/MASTER_CURRENT", shooterCurrent[0]);
            packet.put("Shooter/SLAVE_CURRENT", shooterCurrent[1]);

            packet.put("Shooter/State", superstructure.getSystemState().name());

            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
    }
}
