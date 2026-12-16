package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Live turret tuning. The turret holds straight forward (same code as the 1-driver TeleOp),
 * and you change its settings with the controller while watching it.
 *
 * INIT (Gamepad 1): Cross/A turret calibration (or confirm the saved one), Square/X redo it.
 *
 * After START (Gamepad 1):
 *   D-pad up / down      pick a setting
 *   D-pad right / left   raise / lower it
 *   Cross / A            clear a "Turret stopped" and hold center again
 *
 * Test: push the turret ~20-30 deg off center and let go. Goal: it comes back quickly,
 * overshoots little or not at all, and stops still.
 *
 * Changes here only last until the robot app restarts. When it behaves well, copy the
 * numbers on the screen into Turret.java.
 */
@TeleOp(name = "Turret Tuner", group = "Motor Tests")
public class TurretTuner extends OpMode {
    private static final String[] NAMES = {"kP", "kD", "kS", "MAX_POWER", "TOLERANCE (deg)"};
    private static final double[] STEPS = {0.1, 0.02, 0.01, 0.02, 0.5};

    private TurretController turret;
    private int selected = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0;

    @Override
    public void init() {
        turret = new TurretController(hardwareMap);
    }

    @Override
    public void init_loop() {
        turret.calibrateInInit(gamepad1, telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        turret.centerAtStart();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        // Loop time: long loops make the turret overshoot because it reacts late.
        loopMs = 0.9 * loopMs + 0.1 * loopTimer.milliseconds();
        loopTimer.reset();

        if (gamepad1.dpadUpWasPressed()) selected = (selected + NAMES.length - 1) % NAMES.length;
        if (gamepad1.dpadDownWasPressed()) selected = (selected + 1) % NAMES.length;
        if (gamepad1.dpadRightWasPressed()) change(selected, +STEPS[selected]);
        if (gamepad1.dpadLeftWasPressed()) change(selected, -STEPS[selected]);
        if (gamepad1.aWasPressed()) turret.clearFaultAndCenter();

        turret.updateHold(telemetry);

        telemetry.addData("Loop time", "%.0f ms", loopMs);
        telemetry.addLine();
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addData((i == selected ? "> " : "  ") + NAMES[i], "%.3f", value(i));
        }
        telemetry.addLine();
        telemetry.addLine("D-pad U/D pick | D-pad R/L change | A clear stop + recenter");
        telemetry.addLine("Push the turret off center and let go. Copy good numbers into Turret.java.");
        telemetry.update();
    }

    private double value(int i) {
        switch (i) {
            case 0: return Turret.kP;
            case 1: return Turret.kD;
            case 2: return Turret.kS;
            case 3: return Turret.MAX_POWER;
            default: return Math.toDegrees(Turret.TOLERANCE);
        }
    }

    private void change(int i, double delta) {
        switch (i) {
            case 0: Turret.kP = Math.max(0, Turret.kP + delta); break;
            case 1: Turret.kD = Math.max(0, Turret.kD + delta); break;
            case 2: Turret.kS = Math.max(0, Turret.kS + delta); break;
            case 3: Turret.MAX_POWER = Math.max(0.05, Math.min(1, Turret.MAX_POWER + delta)); break;
            default: Turret.TOLERANCE = Math.toRadians(Math.max(0.5, Math.toDegrees(Turret.TOLERANCE) + delta));
        }
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}