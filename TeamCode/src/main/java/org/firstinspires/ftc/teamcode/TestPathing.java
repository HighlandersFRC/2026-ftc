package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Commands.SequentialCommandGroup;
import org.firstinspires.ftc.teamcode.Commands.Wait;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.DriveIO;
import org.firstinspires.ftc.teamcode.Subsystems.Indexer.Indexer;
import org.firstinspires.ftc.teamcode.Subsystems.Indexer.IndexerIO;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeIO;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.ShooterIO;
import org.firstinspires.ftc.teamcode.Tools.CommandScheduler;
import org.firstinspires.ftc.teamcode.Commands.Pathing.PurePursuit.PurepursuitFollower;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.Peripherals;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Superstate;
import org.firstinspires.ftc.teamcode.Subsystems.Superstructure;

@Autonomous
public class TestPathing extends LinearOpMode {
    @Override 
    public void runOpMode() throws InterruptedException {
        Peripherals peripherals = new Peripherals("Peripherals");
        LimelightHelpers limelight = new LimelightHelpers("ll");
        Drive drive = new Drive("drive", new DriveIO("Drive"), peripherals, limelight);
        Intake intake = new Intake("intake", new IntakeIO("Intake"));
        Shooter shooter = new Shooter("shooter", new ShooterIO("Shooter"));
        Indexer indexer = new Indexer("indexer", new IndexerIO("Indexer"));
        Superstructure superstructure = new Superstructure("System", false, intake, shooter, indexer);
        CommandScheduler scheduler = new CommandScheduler();
        PurepursuitFollower path = new PurepursuitFollower(
                "JudahHappyAuto.kqpath", drive, superstructure);
        SequentialCommandGroup sequence = new SequentialCommandGroup(new Wait(Constants.Drive.PurePursuit.TIP_WAIT_TIME_SECONDS), path);
        boolean driveInitialized = false;
        boolean superstructureInitialized = false;
        boolean cleanupFailed = false;
        String stage = "Drive initialization";
        String failure = null;

        try {
            drive.init(hardwareMap);
            driveInitialized = true;
            stage = "Superstructure initialization";
            superstructure.init(hardwareMap);
            superstructureInitialized = true;
            stage = "Path preparation";
            boolean loaded = path.prepare();
            telemetry.setMsTransmissionInterval(100);
            stage = "Init odometry";
            while (opModeInInit()) {
                drive.periodic();
                Pose2D raw = drive.getPose();
                telemetry.addData("Path", path.getStatus());
                telemetry.addData("Raw sensor X (m)", raw.getX(DistanceUnit.METER));
                telemetry.addData("Raw sensor Y (m)", raw.getY(DistanceUnit.METER));
                telemetry.addData("Raw heading (deg)", raw.getHeading(AngleUnit.DEGREES));
                telemetry.addLine("Check pose by pushing/turning the robot before START.");
                telemetry.update();
                sleep(10);
            }
            if (isStopRequested()) return;
            if (!loaded) {
                stage = "Path preparation";
                throw new IllegalStateException(path.getStatus());
            }

            stage = "Starting command sequence";
            scheduler.schedule(sequence);

            long nextTelemetry = 0;
            while (opModeIsActive()) {
                stage = "Updating odometry";
                drive.periodic();
                stage = "Running " + sequence.getCurrentCommandName();
                scheduler.run();
                stage = "Updating superstructure";
                superstructure.periodic();

                long now = System.nanoTime();
                if (now >= nextTelemetry) {
                    nextTelemetry = now + 100_000_000L;
                    TelemetryPacket packet = new TelemetryPacket();
                    packet.put("Sequence/current", sequence.getCurrentCommandName());
                    packet.put("Follower/status", path.getStatus());
                    packet.put("Follower/success", path.isSuccessful());
                    packet.put("Follower/current X (m)", path.getCurrentX());
                    packet.put("Follower/current Y (m)", path.getCurrentY());
                    packet.put("Follower/target X (m)", path.getTargetX());
                    packet.put("Follower/target Y (m)", path.getTargetY());
                    packet.put("Follower/position error (m)", path.getPositionError());
                    packet.put("Follower/heading error (deg)", Math.toDegrees(path.getHeadingError()));
                    packet.put("Follower/robot X power", path.getRobotXPower());
                    packet.put("Follower/robot Y power", path.getRobotYPower());
                    packet.put("Follower/CCW turn power", path.getTurnPower());

                    packet.put("Pose x", peripherals.getPose().getX(DistanceUnit.METER));
                    packet.put("Pose y", peripherals.getPose().getY(DistanceUnit.METER));
                    packet.put("Pose heading", peripherals.getPose().getHeading(AngleUnit.RADIANS));
                    stage = "Publishing telemetry";
                    FtcDashboard.getInstance().sendTelemetryPacket(packet);

                    telemetry.addData("Command", sequence.getCurrentCommandName());
                    telemetry.addData("Path", path.getStatus());
                    telemetry.addData("Successful", path.isSuccessful());
                    telemetry.addData("Position error", "%.3f m", path.getPositionError());
                    telemetry.addData("Heading error", "%.1f deg", Math.toDegrees(path.getHeadingError()));
                    telemetry.update();
                }
                // The prepared path is "finished" until the Wait command starts it.
                // Only the entire sequence can determine when this OpMode is done.
                if (sequence.isFinished()) {
                    if (!path.isSuccessful()) {
                        failure = path.getStatus();
                    }
                    telemetry.addData("Path", path.getStatus());
                    telemetry.update();
                    break;
                }
                sleep(10);
            }
        } catch (RuntimeException e) {
            failure = stage + ": " + e;
            RobotLog.ee("TestPathing", e, failure);
        } finally {
            try {
                sequence.end();
            } catch (RuntimeException e) {
                RobotLog.ee("TestPathing", e, "Sequence cleanup failed");
                cleanupFailed = true;
                if (failure == null) failure = "Sequence cleanup: " + e;
            }
            try {
                if (driveInitialized) drive.stopMotors();
            } catch (RuntimeException e) {
                RobotLog.ee("TestPathing", e, "Drive cleanup failed");
                cleanupFailed = true;
                if (failure == null) failure = "Drive cleanup: " + e;
            }
            try {
                if (superstructureInitialized) {
                    superstructure.setWantedState(Superstate.DEFAULT);
                    superstructure.periodic();
                }
            } catch (RuntimeException e) {
                RobotLog.ee("TestPathing", e, "Superstructure cleanup failed");
                cleanupFailed = true;
                if (failure == null) failure = "Superstructure cleanup: " + e;
            }
        }

        // Keep failures visible on the Driver Station after hardware has been stopped.
        if (failure != null) {
            RobotLog.ee("TestPathing", failure);
            if (cleanupFailed) {
                telemetry.addData("TestPathing error", failure);
                telemetry.addLine("Cleanup failed; stopping OpMode.");
                telemetry.update();
                requestOpModeStop();
                return;
            }
            while (!isStopRequested() && (opModeInInit() || opModeIsActive())) {
                telemetry.addData("TestPathing error", failure);
                telemetry.addLine("Stopped outputs. Press STOP to exit.");
                telemetry.update();
                sleep(100);
            }
        }
    }
}
