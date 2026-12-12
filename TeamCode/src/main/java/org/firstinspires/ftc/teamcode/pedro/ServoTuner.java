package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Test OpMode for finding servo positions. Nothing else on the robot moves.
 *
 * Each servo starts where the real code puts it at INIT, so nothing jumps when you press INIT.
 * Nudge a servo until it is where you want it, then copy the number on the screen into the code.
 *
 *   D-pad left/right   pick a servo
 *   D-pad up/down      small step (1 deg)
 *   RB / LB            big step   (10 deg)
 *   A / B              jump to the code's two saved positions, to compare
 */
@TeleOp(name = "Servo Tuner", group = "Motor Tests")
public class ServoTuner extends OpMode {

    /** One servo: its config name, how its number is shown, and the code's two saved positions. */
    private static final class Tuned {
        final String label;
        final String configName;
        final boolean degrees;      // true: shown in degrees out of 300
        final double smallStep, bigStep;
        final String nameA, nameB;  // what the code calls the two saved positions
        final double codeA, codeB;  // in the same units as the screen
        final String whereInCode;
        Servo servo;
        double value;               // degrees out of 300

        Tuned(String label, String configName, boolean degrees, double smallStep, double bigStep,
              String nameA, double codeA, String nameB, double codeB, String whereInCode) {
            this.label = label;
            this.configName = configName;
            this.degrees = degrees;
            this.smallStep = smallStep;
            this.bigStep = bigStep;
            this.nameA = nameA;
            this.codeA = codeA;
            this.nameB = nameB;
            this.codeB = codeB;
            this.whereInCode = whereInCode;
            this.value = codeA;
        }

        double max() { return degrees ? 300 : 1; }

        void apply() {
            value = Math.max(0, Math.min(max(), value));
            if (servo != null) servo.setPosition(degrees ? value / 300.0 : value);
        }

        String show(double v) {
            return degrees ? String.format("%.0f deg", v) : String.format("%.2f", v);
        }
    }

    private final Tuned[] servos = {
            new Tuned("Gate (blocker)", "blocker", true, 1, 10,
                    "GATE_CLOSED_DEG", Shooter.GATE_CLOSED_DEG,
                    "GATE_OPEN_DEG", Shooter.GATE_OPEN_DEG,
                    "Shooter.java")
    };

    private int selected = 0;

    @Override
    public void init() {
        for (Tuned t : servos) {
            t.servo = hardwareMap.tryGet(Servo.class, t.configName);
            // Same 300-degree setup as Shooter, so the degrees here match the code.
            if (t.servo instanceof ServoImplEx && t.degrees) {
                ((ServoImplEx) t.servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
            }            t.value = t.codeA;
            t.apply();
        }
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Servos are at their normal INIT positions. Press START to adjust.");
        showAll();
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed()) selected = (selected + 1) % servos.length;
        if (gamepad1.dpadLeftWasPressed()) selected = (selected + servos.length - 1) % servos.length;

        Tuned t = servos[selected];
        if (gamepad1.dpadUpWasPressed()) t.value += t.smallStep;
        if (gamepad1.dpadDownWasPressed()) t.value -= t.smallStep;
        if (gamepad1.rightBumperWasPressed()) t.value += t.bigStep;
        if (gamepad1.leftBumperWasPressed()) t.value -= t.bigStep;
        if (gamepad1.aWasPressed()) t.value = t.codeA;
        if (gamepad1.bWasPressed()) t.value = t.codeB;
        t.apply();

        telemetry.addData("Adjusting", t.label);
        if (t.servo == null) {
            telemetry.addLine("Not in the robot config as \"" + t.configName + "\". Add it as a Servo.");
        } else {
            telemetry.addData("Now at", t.show(t.value));
            telemetry.addData("Code " + t.nameA + " (A)", t.show(t.codeA));
            telemetry.addData("Code " + t.nameB + " (B)", t.show(t.codeB));
            telemetry.addData("Change it in", t.whereInCode);
        }
        telemetry.addLine();
        showAll();
        telemetry.addLine();
        telemetry.addLine("D-pad L/R: pick servo | D-pad U/D: small step | RB/LB: big step | A/B: code positions");
        telemetry.update();
    }

    private void showAll() {
        for (int i = 0; i < servos.length; i++) {
            Tuned t = servos[i];
            String status = t.servo == null ? "NOT CONFIGURED" : t.show(t.value);
            telemetry.addData((i == selected ? "> " : "  ") + t.label, status);
        }
    }
}