
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutonTest")
public class AutonTest extends OpMode {

    private Follower follower;

    // Autonomous states
    private enum AutoState {
        START_FIRST_PATH,
        WAIT_FOR_FIRST_PATH,
        START_SECOND_PATH,
        WAIT_FOR_SECOND_PATH,
        COMPLETE
    }

    private AutoState autoState = AutoState.START_FIRST_PATH;

    // Robot positions (inches, radians)
    private static final Pose START_POSE =
            new Pose(12, 12, Math.toRadians(90));

    private static final Pose FIRST_TARGET =
            new Pose(24, 72, Math.toRadians(90));

    private static final Pose SECOND_TARGET =
            new Pose(12, 132, Math.toRadians(0));

    // Pedro Pathing 3 paths
    private Path firstPath;
    private Path secondPath;

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        follower.setPose(START_POSE);

        buildPaths();

        telemetry.addLine("Autonomous ready");
        telemetry.update();
    }

    @Override
    public void start() {

        follower.setPose(START_POSE);

        autoState = AutoState.START_FIRST_PATH;
    }

    @Override
    public void loop() {

        // Update Pedro every loop
        follower.update();

        // Update state machine
        autonomousPathUpdate();

        Pose currentPose = follower.pose();

        telemetry.addData("X", currentPose.x());
        telemetry.addData("Y", currentPose.y());
        telemetry.addData(
                "Heading",
                Math.toDegrees(currentPose.heading())
        );

        telemetry.addData("State", autoState);

        if (autoState == AutoState.COMPLETE) {
            telemetry.addLine("Autonomous complete!");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        follower.stop();
    }

    // Build both paths
    private void buildPaths() {

        // Path 1: (12,12,90) to (24,72,90)
        firstPath = Paths.line(START_POSE, FIRST_TARGET)
                .constant(START_POSE.heading());

        // Path 2: (24,72,90) to (12,132,0)
        secondPath = Paths.line(FIRST_TARGET, SECOND_TARGET)
                .linear(
                        FIRST_TARGET.heading(),
                        SECOND_TARGET.heading()
                );
    }

    // Finite state machine
    private void autonomousPathUpdate() {

        switch (autoState) {

            case START_FIRST_PATH:

                follower.follow(firstPath);

                autoState = AutoState.WAIT_FOR_FIRST_PATH;
                break;

            case WAIT_FOR_FIRST_PATH:

                if (!follower.isBusy()) {
                    autoState = AutoState.START_SECOND_PATH;
                }
                break;

            case START_SECOND_PATH:

                follower.follow(secondPath);

                autoState = AutoState.WAIT_FOR_SECOND_PATH;
                break;

            case WAIT_FOR_SECOND_PATH:

                if (!follower.isBusy()) {
                    autoState = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:

                // Nothing else to do
                break;
        }
    }
}
