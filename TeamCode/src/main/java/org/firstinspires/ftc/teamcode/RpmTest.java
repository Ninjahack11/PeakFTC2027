package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

/**
 * RPM TEST: find the RPM that really goes in at a few distances. Same tracking, aim, wheel and stopper as Match
 * TeleOp (TrackingShooter), but YOU set the RPM. Every result is logged on screen and in rpm_test.txt.
 *
 * INIT: D-pad left/right = alliance. Robot on that alliance's GARDEN start spot (Blue Top Garden / Red Bottom Garden),
 * turret CENTRED. (Or anywhere: the tags find it, give it a few seconds.)
 *
 * GAMEPAD 1
 *   Sticks .............. drive (slow, robot-centric)
 *   D-pad up / down ..... RPM +50 / -50        D-pad right / left ... RPM +10 / -10
 *   OPTIONS ............. RPM = what the model says for this spot (starting point)
 *   R2 (hold) ........... SHOOT: stopper opens once the wheel is at the RPM, intake full power
 *   L2 .................. intake on / off (collect)
 *   CROSS ............... log "IN"      SQUARE ... log "SHORT"      TRIANGLE ... log "LONG"
 * Send the logged lines (distance, side angle, RPM, result) to whoever tunes the model.
 */
@TeleOp(name = "RPM Test", group = "Test")
public class RpmTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        Follower follower = Constants.create(hardwareMap);
        boolean red = false;
        boolean[] held = new boolean[12];
        List<String> log = new ArrayList<>();

        TrackingShooter sh;
        Thread.sleep(500);
        while (true) {   // INIT: pick the alliance (rebuilds nothing until START)
            if (isStopRequested()) return;
            boolean l = gamepad1.dpad_left, r = gamepad1.dpad_right;
            if ((l && !held[0]) || (r && !held[1])) red = !red;
            held[0] = l; held[1] = r;
            telemetry.addLine("RPM TEST. D-pad left/right = alliance: " + (red ? "RED" : "BLUE"));
            telemetry.addLine("Robot on the " + (red ? "Red Bottom Garden" : "Blue Top Garden") + " start spot, TURRET CENTRED, then START.");
            telemetry.update();
            if (opModeIsActive() || !opModeInInit()) break;
        }
        if (isStopRequested()) return;

        AutoShooter gun = new AutoShooter(follower, red);     // only for its start-pose setup
        sh = gun.sh;
        Pose start = red ? new Pose(58.96, 9, Math.toRadians(90)) : new Pose(82.54, 132.5, Math.toRadians(270));
        gun.init(hardwareMap, start);

        TrackingShooter.Cmd cmd = new TrackingShooter.Cmd();
        double setRpm = 1800;
        boolean intakeOn = false;
        ElapsedTime loop = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = Math.max(loop.seconds(), 1e-3);
            loop.reset();
            double now = System.nanoTime() / 1e6;
            follower.update();
            Pose p = follower.pose();
            Velocity v = follower.velocity();
            sh.sense(now, dt, true, p.x(), p.y(), p.heading(), Math.toDegrees(v.omega), Math.hypot(v.vx, v.vy));

            boolean[] b = {gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_right, gamepad1.dpad_left, gamepad1.options,
                    gamepad1.left_trigger > 0.2, gamepad1.cross, gamepad1.square, gamepad1.triangle};
            boolean[] pr = new boolean[b.length];
            for (int i = 0; i < b.length; i++) { pr[i] = b[i] && !held[i + 2]; held[i + 2] = b[i]; }
            if (pr[0]) setRpm += 50;
            if (pr[1]) setRpm -= 50;
            if (pr[2]) setRpm += 10;
            if (pr[3]) setRpm -= 10;
            if (pr[4] && sh.w != null) setRpm = Math.round(sh.shot.rpm(sh.w) / 10) * 10;
            setRpm = Math.max(0, Math.min(ShotModel.MAX_RPM, setRpm));
            if (pr[5]) intakeOn = !intakeOn;
            String result = pr[6] ? "IN" : pr[7] ? "SHORT" : pr[8] ? "LONG" : null;
            if (result != null) {
                String line = sh.geo == null ? String.format("no distance (not in front of the cell) | %.0f RPM | %s", setRpm, result)
                        : String.format("%.1f in, %.0f deg, %.0f RPM (model %.0f) -> %s", sh.geo[0], sh.geo[1], setRpm,
                        sh.w != null ? sh.shot.rpm(sh.w) : Double.NaN, result);
                log.add(0, line);
                appendLog(line);
            }

            // slow robot-centric driving to move between spots
            double fwd = -gamepad1.left_stick_y * 0.4, left = -gamepad1.left_stick_x * 0.4, turn = -gamepad1.right_stick_x * 0.3;
            follower.manual(new DrivePowers(fwd, left, turn));

            boolean r2 = gamepad1.right_trigger > 0.2;
            cmd.wheelOn = true;
            cmd.shootHeld = true;                 // wheel always at the set RPM
            cmd.shooting = r2;
            cmd.intake = intakeOn ? TrackingShooter.Intake.COLLECT : TrackingShooter.Intake.HOLD;
            cmd.aimActive = true;
            cmd.fullFeed = true;
            cmd.rpmOverride = setRpm;
            sh.act(now, dt, cmd);

            telemetry.addData("DISTANCE", sh.geo == null ? "-- (drive in FRONT of our up cell / let the camera see the tags)"
                    : String.format("%.1f in, side %.0f deg", sh.geo[0], sh.geo[1]));
            telemetry.addData("RPM", "set %.0f | wheel %.0f | model says %s", setRpm, sh.rpm, sh.w != null ? String.format("%.0f", sh.shot.rpm(sh.w)) : "--");
            telemetry.addData("STOPPER", "%s | %s", sh.gateArmed ? "OPEN" : "closed", r2 ? sh.feedNote : "hold R2 to shoot");
            telemetry.addData("TURRET", "%.1f deg | %s", sh.turretDeg, sh.aim);
            telemetry.addData("POSITION", "%s | %s", sh.loc.posKnown ? String.format("x %.0f y %.0f", sh.fp[0], sh.fp[1]) : "not known", sh.loc.note);
            telemetry.addLine("CROSS = IN   SQUARE = SHORT   TRIANGLE = LONG   (OPTIONS = model RPM)");
            telemetry.addLine("---- LOG (newest first, also saved in rpm_test.txt) ----");
            for (int i = 0; i < Math.min(10, log.size()); i++) telemetry.addLine(log.get(i));
            telemetry.update();
        }
        follower.manual(DrivePowers.zero());
        sh.stop();
    }

    private static void appendLog(String line) {
        try {
            File f = AppUtil.getInstance().getSettingsFile("rpm_test.txt");
            String old = f.exists() ? ReadWriteFile.readFile(f) : "";
            ReadWriteFile.writeFileOrThrow(f, old + line + "\n");
        } catch (Exception ignored) { }
    }
}
