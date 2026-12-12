package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.MainTeleOp.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * STOPPER TEST: find the stopper servo's real CLOSED and OPEN positions and save them for every Match OpMode and auto
 * (peak_shooter.txt "gate <closed> <open>", read by TrackingShooter). Nothing else moves.
 *
 * GAMEPAD 1
 *   D-pad up / down ...... position +0.05 / -0.05      Right / left bumper ... +0.01 / -0.01
 *   CROSS ................ go to the saved CLOSED      CIRCLE ................ go to the saved OPEN
 *   TRIANGLE ............. SAVE this position as OPEN  SQUARE ................ SAVE this position as CLOSED
 */
@TeleOp(name = "Stopper Test", group = "Test")
public class StopperTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo gate = hardwareMap.get(Servo.class, GATE_NAME);
        TrackingShooter.loadGatePositions();
        double pos = GATE_BLOCK_POS;
        boolean[] held = new boolean[8];
        String note = "";

        telemetry.addLine("STOPPER TEST: START, then move it with the D-pad / bumpers. Save OPEN (TRIANGLE) and CLOSED (SQUARE).");
        telemetry.addData("Saved", "closed %.2f | open %.2f", GATE_BLOCK_POS, GATE_OPEN_POS);
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            boolean[] now = {gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.right_bumper, gamepad1.left_bumper,
                    gamepad1.cross, gamepad1.circle, gamepad1.triangle, gamepad1.square};
            boolean[] p = new boolean[8];
            for (int i = 0; i < 8; i++) { p[i] = now[i] && !held[i]; held[i] = now[i]; }
            if (p[0]) pos += 0.05;
            if (p[1]) pos -= 0.05;
            if (p[2]) pos += 0.01;
            if (p[3]) pos -= 0.01;
            if (p[4]) pos = GATE_BLOCK_POS;
            if (p[5]) pos = GATE_OPEN_POS;
            pos = Math.max(0, Math.min(1, Math.round(pos * 100) / 100.0));
            if (p[6]) { GATE_OPEN_POS = pos; note = save(); }
            if (p[7]) { GATE_BLOCK_POS = pos; note = save(); }
            gate.setPosition(pos);

            telemetry.addData("Stopper position", "%.2f", pos);
            telemetry.addData("Saved", "CLOSED %.2f | OPEN %.2f", GATE_BLOCK_POS, GATE_OPEN_POS);
            telemetry.addLine("D-pad +-0.05, bumpers +-0.01 | CROSS = saved closed, CIRCLE = saved open");
            telemetry.addLine("TRIANGLE = save as OPEN, SQUARE = save as CLOSED");
            if (!note.isEmpty()) telemetry.addLine(note);
            telemetry.update();
        }
    }

    private static String save() {
        boolean ok = TrackingShooter.saveLine(String.format("gate %.2f %.2f", GATE_BLOCK_POS, GATE_OPEN_POS), "gate");
        return ok ? String.format("SAVED: closed %.2f, open %.2f (every Match OpMode + auto uses these)", GATE_BLOCK_POS, GATE_OPEN_POS)
                : "COULD NOT SAVE";
    }
}
