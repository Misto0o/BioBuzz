package org.firstinspires.ftc.teamcode.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.PoseFactory;
import static com.pedropathing.api.Paths.*;
import org.firstinspires.ftc.teamcode.Robot.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.Robot.Pinpoint;

@Autonomous(name = "Shoot and Path Auto", group = "Autonomous")
public class redSimpleAuto extends LinearOpMode {

    private Follower follower;
    private Transfer transfer;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Defined poses
    private final Pose startShootPos = poseFactory.of(56, 8, 90);
    private final Pose autoPathPos = poseFactory.of(5.7274, 105.3415, 90);

    @Override
    public void runOpMode() throws InterruptedException {
        // 1. Initialize the follower and mechanisms
        follower = Constants.create(hardwareMap);
        transfer = new Transfer(hardwareMap);

        // 2. Set the robot's initial starting position on the field
        follower.setPose(startShootPos);

        // 3. Build the movement path
        Path path = line(startShootPos, autoPathPos).linear(startShootPos, autoPathPos);

        telemetry.addData("Status", "Initialized and Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ── STEP 4: SHOOTING SEQUENCE AT START POSITION ──────────────────
        transfer.on();

        long shootTimer = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - shootTimer < 2500)) {
            follower.update();
        }

        transfer.off();

        // ── STEP 5: FOLLOW THE PATH TO THE ENDING POSITION ───────────────
        // Pass boolean parameter for hold end (e.g., true)
        // Use lowercase 'follower' and the .follow() method
        follower.follow(path);

        while (opModeIsActive() && follower.isBusy()) {
            follower.update();

            // Corrected telemetry methods using follower.pose()
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
        telemetry.addData("Status", "Autonomous Complete!");
        telemetry.update();
    }
}