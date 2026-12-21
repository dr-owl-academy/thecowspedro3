package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Blue alliance nearest-hive auto-aim and robot-centric mecanum drive.
 * All controls use gamepad 1. No flywheel, intake, feeder or hood writes.
 * INIT: Keep the robot stationary at (9, 9, 90 deg).
 *       Pinpoint receives the fixed pose once when READY. No buttons needed.
 * PLAY: Sets turretTurner to 0.50 (left). Wait until the turret has settled.
 *       Left stick drives/ strafes; right stick X rotates the chassis.
 *       Tap A to toggle continuous nearest-alliance-opening tracking; B stops it.
 *       At a servo travel limit, automatically return to 0.50 and resume aiming.
 *       Hold X with auto-aim off to return to 0.50. Y selects launcher.
 * Pinpoint cannot see which opening is up. This is a swivel test only.
 * Without launcher measurements both launchers aim from the robot center.
 *
 * In this field frame (inches),
 * the audience/red corner is (0,0), +X points to blue, +Y away from the
 * audience, 0 degrees is +X, +90 is +Y. Positive turret yaw is left/CCW.
 */
@TeleOp(name = "Auto Aim Blue", group = "The Cows")
public class AutoAimBlue extends OpMode {
    // From the team's Pedro v3 Constants. Recheck if either pod has been moved.
    static final double X_POD_IN = -3.106201960780727;
    static final double Y_POD_IN = -6.681254800898323;
    static final String PINPOINT_NAME = "pinpoint";

    // Nominal opening centers in the team's 144-inch field frame. Verify on the field.
    // FIRST BIOBUZZ figures 9-8 to 9-10. Lateral offset = 25.5 / 2.
    // Along field = (42.91/2 - (59.55-43.95)*sin(30)) / cos(30).
    static final double MID = 72.0, SIDE = 12.75, END = 15.77;
    static final int ALLIANCE_SIDE = 1;
    static final String ALLIANCE_NAME = "Blue";

    // Each row takes FOUR measurements in mm, with launcher pointing forward:
    // center to pivot (forward, left), pivot to ball release (forward, left).
    // Back and right are negative. A measured zero is OK. Keep unknowns as NaN.
    // Without geometry both launchers use the same approximate center bearing.
    static final double UNKNOWN = Double.NaN;
    static final LauncherGeometry POLLEN = new LauncherGeometry(UNKNOWN, UNKNOWN, UNKNOWN, UNKNOWN);
    static final LauncherGeometry NECTAR = new LauncherGeometry(UNKNOWN, UNKNOWN, UNKNOWN, UNKNOWN);

    // Team's turretTurner: positional servo, 72 teeth driving 160 teeth.
    // Increasing servo position turns the shooter left as viewed from above.
    static final String SERVO_NAME = "turretTurner";
    // 4.5 servo turns total, 2.25 turns in each direction from 0.50.
    static final double SERVO_TRAVEL_DEG = 1620.0;
    static final double DRIVER_TEETH = 72.0, SHOOTER_TEETH = 160.0;
    static final double DEG_PER_UNIT = SERVO_TRAVEL_DEG * DRIVER_TEETH / SHOOTER_TEETH;
    static final double CENTER_POS = 0.50;
    // Nominally left at 0.50. This angle only affects the field bearing calculation.
    // The servo midpoint stays fixed even if the measured mounting angle changes.
    static final double CENTER_YAW_DEG = 90.0;
    // Servo shaft +/-810 degrees. Geared shooter +/-364.5 degrees from the midpoint.
    // Only the positional servo's full command range applies. No wire stops.
    static final double MIN_DEG = (0.0 - CENTER_POS) * DEG_PER_UNIT;
    static final double MAX_DEG = (1.0 - CENTER_POS) * DEG_PER_UNIT;
    static final double TEST_DEG_PER_SEC = 360.0; // Shooter command degrees/second
    static final double DRIVE_POWER = .50;  // Limited speed for aim testing.
    private boolean autoAim, returningToCenter;
    private DcMotor leftFront, rightFront, leftBack, rightBack;
    private boolean driveReady, driveReleased;

    private GoBildaPinpointDriver odo;
    private Servo swivel;
    static final double START_X = 9.0, START_Y = 9.0, START_HEADING_DEG = 90.0;
    private double x, y, heading;
    private boolean startPoseSet, poseValid;
    private double commandedDeg, lastTime;
    private boolean nectar, waitForARelease, waitForXRelease;

    @Override public void init() {
        odo = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        odo.setOffsets(X_POD_IN, Y_POD_IN, DistanceUnit.INCH);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.recalibrateIMU();  // Keep the robot still until READY.
        swivel = hardwareMap.tryGet(Servo.class, SERVO_NAME);
        if (swivel != null) swivel.setDirection(Servo.Direction.FORWARD);
        initDrive();
        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("Keep still while Pinpoint calibrates.");
        telemetry.update();
    }

    private boolean readPose() {
        odo.update();
        x = odo.getPosX(DistanceUnit.INCH);
        y = odo.getPosY(DistanceUnit.INCH);
        heading = odo.getHeading(AngleUnit.RADIANS);
        return odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
    }

    // One automatic pose write per OpMode. Never reset the pose while driving.
    private void updateFieldPose() {
        boolean readingOK = readPose();

        if (!startPoseSet
                && odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            odo.setPosition(new Pose2D(DistanceUnit.INCH, START_X, START_Y,
                    AngleUnit.DEGREES, START_HEADING_DEG));
            startPoseSet = true;
            poseValid = false;
            return;
        }
        poseValid = startPoseSet && readingOK && inField(x, y);
    }

    private void showPose() {
        telemetry.addData("Pinpoint", odo.getDeviceStatus());
        telemetry.addData("Actual X / Y / heading", "%.2f / %.2f in / %.1f deg",
                x, y, Math.toDegrees(heading));
        telemetry.addData("Starting pose", startPoseSet ? "SET (9, 9, 90)" : "Waiting for READY");
        telemetry.addData("Field pose", poseValid ? "READY" : "UNAVAILABLE");
    }

    @Override public void init_loop() {
        updateFieldPose();
        showPose();
        telemetry.addLine("No confirmation needed. Start at 9,9,90.");
        telemetry.addLine(swivel == null ? "Preview only. No turretTurner servo."
                : "PLAY moves the servo to 0.50 (left). Clear the turret.");
        telemetry.addData("Drive", driveReady ? "Ready, 50% test power" : "Missing drivetrain motor");
        telemetry.addLine(ALLIANCE_NAME + " alliance. Nearest opening selected automatically.");
        telemetry.update();
    }

    @Override public void start() {
        autoAim = false;
        returningToCenter = false;
        driveReleased = false;
        waitForARelease = gamepad1.a;
        // The position is always the physical midpoint. No homing or zeroing.
        commandedDeg = 0.0;  // Displacement relative to 0.50, in shooter degrees.
        if (swivel != null) swivel.setPosition(CENTER_POS);
        waitForXRelease = gamepad1.x;
        lastTime = getRuntime();
    }

    @Override public void loop() {
        updateFieldPose();
        double now = getRuntime(), dt = clip(now - lastTime, 0, .05);
        lastTime = now;
        if (startPoseSet) updateDrive();
        else stopDrive();

        if (gamepad1.yWasPressed()) nectar = !nectar;
        boolean toggle = gamepad1.aWasPressed() && !waitForARelease;
        if (!gamepad1.a) waitForARelease = false;
        if (!gamepad1.x) waitForXRelease = false;
        if (!poseValid || gamepad1.b || swivel == null) autoAim = false;
        else if (toggle) autoAim = !autoAim;
        if (!autoAim) returningToCenter = false;

        LauncherGeometry layout = nectar ? NECTAR : POLLEN;
        int end = nearestAllianceEnd(x, y);
        Aim aim = poseValid ? solve(x, y, heading, ALLIANCE_SIDE, end, layout) : null;
        showPose();
        telemetry.addData("Target", "%s %s / %s", ALLIANCE_NAME, end < 0 ? "Audience" : "Far",
                nectar ? "Nectar" : "Pollen");
        telemetry.addData("Opening (in)", "%.2f, %.2f", MID + ALLIANCE_SIDE * SIDE, MID + end * END);
        if (aim != null) {
            telemetry.addData(layout.known ? "Launch yaw / range" : "CENTER ESTIMATE",
                    "%+.1f deg / %.1f in", aim.yaw, aim.distance);
            telemetry.addLine("Yaw from forward, positive = left");
        }

        double target = aim == null ? Double.NaN : legalAngle(
                aim.yaw - CENTER_YAW_DEG, commandedDeg, MIN_DEG, MAX_DEG);
        if (!returningToCenter && Double.isFinite(target))
            telemetry.addData("Target servo", "%.5f", servoPosition(target));

        String state;
        if (swivel == null) state = "Preview only. Check turretTurner in Robot Config.";
        else if (!poseValid) state = startPoseSet ? "Pinpoint pose unavailable." : "Waiting for Pinpoint READY.";
        else if (gamepad1.b) state = "Tracking off.";
        else if (!autoAim) {
            if (gamepad1.x && !waitForXRelease && !gamepad1.a) {
                moveToward(0, dt);
                state = "Returning to 0.50.";
            } else state = "Tap A to enable continuous auto-aim.";
        } else if (returningToCenter || (aim != null && !Double.isFinite(target))) {
            // Keep auto-aim active. Finish the full return to the midpoint
            // before calculating a new aiming command from the live robot pose.
            returningToCenter = true;
            moveToward(0.0, dt);
            telemetry.addData("Target servo", "%.5f", CENTER_POS);
            state = "Travel limit: returning to 0.50 automatically.";
            if (commandedDeg == 0.0) {
                returningToCenter = false;
                state = "Centered. Resuming auto-aim.";
            }
        } else if (aim == null) state = "Too close to target. Waiting for valid angle.";
        else {
            // Swivel test: nearest geometric opening even when its cell is down.
            // Never run a feeder or wheel from this state.
            moveToward(target, dt);
            state = layout.known ? "Tracking selected launcher" : "Tracking from robot center (approx.)";
        }
        telemetry.addData("Auto-aim", autoAim ? "ON" : "OFF");
        telemetry.addData("Swivel", state);
        telemetry.addLine("Nearest opening only. Upright cell unknown; no shooting.");
        if (swivel != null) telemetry.addData("Commanded servo / turn from left", "%.5f / %+.1f deg",
                servoPosition(commandedDeg), commandedDeg);
        telemetry.addData("Drive", driveReady ? "50% power" : "Missing drivetrain motor");
        telemetry.addLine("Sticks drive | A toggles aim | B stops aim | X centers when off");
        telemetry.update();
    }

    // Both alliance openings have the same X, and are symmetric about y=72.
    static int nearestAllianceEnd(double x, double y) {
        double dx = MID + ALLIANCE_SIDE * SIDE - x;
        double nearDy = MID - END - y, farDy = MID + END - y;
        return dx * dx + nearDy * nearDy <= dx * dx + farDy * farDy ? -1 : 1;
    }

    private void initDrive() {
        leftFront = hardwareMap.tryGet(DcMotor.class, "leftFront");
        rightFront = hardwareMap.tryGet(DcMotor.class, "rightFront");
        leftBack = hardwareMap.tryGet(DcMotor.class, "leftBack");
        rightBack = hardwareMap.tryGet(DcMotor.class, "rightBack");
        DcMotor[] motors = {leftFront, rightFront, leftBack, rightBack};
        driveReady = true;
        for (int i = 0; i < motors.length; i++) {
            DcMotor motor = motors[i];
            if (motor == null) {
                driveReady = false;
                continue;
            }
            motor.setPower(0);
            motor.setDirection(i == 0 || i == 2 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    private void updateDrive() {
        if (!driveReady) return;
        double forward = -gamepad1.left_stick_y;
        double right = gamepad1.left_stick_x;
        double clockwise = gamepad1.right_stick_x;
        if (!driveReleased) {
            // Require sticks released once after PLAY so a held INIT stick cannot move the robot.
            driveReleased = Math.abs(forward) < .08 && Math.abs(right) < .08 && Math.abs(clockwise) < .08;
            stopDrive();
            return;
        }
        double[] p = mecanum(forward, right, clockwise);
        leftFront.setPower(p[0]);
        rightFront.setPower(p[1]);
        leftBack.setPower(p[2]);
        rightBack.setPower(p[3]);
    }

    static double[] mecanum(double forward, double right, double clockwise) {
        forward = Math.abs(forward) < .05 ? 0 : forward;
        right = Math.abs(right) < .05 ? 0 : right;
        clockwise = Math.abs(clockwise) < .05 ? 0 : clockwise;
        double[] p = {forward + right + clockwise, forward - right - clockwise,
                forward - right + clockwise, forward + right - clockwise};
        double max = 1;
        for (double n : p) max = Math.max(max, Math.abs(n));
        for (int i = 0; i < p.length; i++) p[i] = DRIVE_POWER * p[i] / max;
        return p;
    }

    private void stopDrive() {
        for (DcMotor motor : new DcMotor[]{leftFront, rightFront, leftBack, rightBack})
            if (motor != null) motor.setPower(0);
    }

    @Override public void stop() {
        autoAim = false;
        returningToCenter = false;
        stopDrive();
    }

    private void moveToward(double target, double dt) {
        double step = TEST_DEG_PER_SEC * dt;
        command(clip(target, commandedDeg - step, commandedDeg + step));
    }

    private void command(double displacement) {
        swivel.setPosition(servoPosition(displacement));
        commandedDeg = displacement;
    }

    static final class LauncherGeometry {
        final double forward, left, releaseF, releaseL;
        final boolean known;
        LauncherGeometry(double f, double l, double rf, double rl) {
            known = Double.isFinite(f) && Double.isFinite(l)
                    && Double.isFinite(rf) && Double.isFinite(rl);
            forward = known ? f / 25.4 : 0;
            left = known ? l / 25.4 : 0;
            releaseF = known ? rf / 25.4 : 0;
            releaseL = known ? rl / 25.4 : 0;
        }
    }

    static final class Aim {
        final double yaw, distance;
        final boolean openSide;
        Aim(double yaw, double distance, boolean openSide) {
            this.yaw = yaw;
            this.distance = distance;
            this.openSide = openSide;
        }
    }

    // Field inches, heading in radians. Solve for yaw from robot forward in degrees.
    static Aim solve(double x, double y, double h, int side, int end, LauncherGeometry layout) {
        if (!inField(x, y) || !Double.isFinite(h) || Math.abs(side) != 1
                || Math.abs(end) != 1) return null;
        double c = Math.cos(h), s = Math.sin(h);
        double px = x + c * layout.forward - s * layout.left;
        double py = y + s * layout.forward + c * layout.left;
        double dx = MID + side * SIDE - px;
        double dy = MID + end * END - py;
        // In aligned launcher axes the target lies at (releaseF + distance, releaseL).
        double alongSq = dx * dx + dy * dy - layout.releaseL * layout.releaseL;
        if (!(alongSq > 1e-8)) return null;
        double along = Math.sqrt(alongSq);
        double range = along - layout.releaseF;
        if (!(range >= 0.5) || !Double.isFinite(range)) return null;
        double aimHeading = Math.atan2(dy, dx) - Math.atan2(layout.releaseL, along);
        double yaw = wrap(Math.toDegrees(aimHeading - h));
        // Geometric half-plane check only. Does not predict clearance or ball flight.
        return new Aim(yaw, range, -end * Math.sin(aimHeading) > 1e-8);
    }

    // Keep tracking on the closest revolution across +180 / -180. Do not
    // unexpectedly sweep a full turn at an endpoint. Automatically unwind to 0.50 there.
    static double legalAngle(double requested, double current, double lo, double hi) {
        if (!(current >= lo && current <= hi)) return Double.NaN;
        double delta = wrap(requested - current);
        if (delta == -180 && current < 0) delta = 180;
        double result = current + delta;
        return result >= lo - 1e-8 && result <= hi + 1e-8
                ? clip(result, lo, hi) : Double.NaN;
    }

    // Signed, continuous shooter displacement from the 0.50 orientation.
    // 0.1 servo units * (1620 * 72 / 160) = 72.9 degrees at the shooter.
    static double servoPosition(double displacement) {
        if (!(displacement >= MIN_DEG && displacement <= MAX_DEG))
            throw new IllegalArgumentException("Outside servo travel");
        return clip(CENTER_POS + displacement / DEG_PER_UNIT, 0, 1);
    }

    static boolean inField(double x, double y) {
        return x > 0 && x < 144 && y > 0 && y < 144;
    }
    static double wrap(double d) {
        return d - 360 * Math.floor((d + 180) / 360);
    }
    private static double clip(double n, double lo, double hi) {
        return Math.max(lo, Math.min(hi, n));
    }
}