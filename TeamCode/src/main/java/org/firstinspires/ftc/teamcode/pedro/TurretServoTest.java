package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Standalone turret servo test. Uses no other file in the project. No auto-aim, no limits,
 * no calibration: the stick drives the servo directly.
 *
 * WATCH THE WIRES. Nothing stops the turret at its cable limits, so let go of the stick
 * before any wire gets tight.
 *
 *   Right stick left/right   turn the turret (power = stick x max power)
 *   D-pad up / down          max power +0.1 / -0.1 (starts at 0.3)
 *   A (Cross)                reset the encoder reading to 0 here
 *
 * Config: "turret" as a Continuous Rotation Servo.
 * Optional: "turretEncoder" (the motor port the turret's REV encoder is plugged into),
 * to see whether the encoder counts while the turret moves.
 */
@TeleOp(name = "Turret Servo Test", group = "Motor Tests")
public class TurretServoTest extends OpMode {
    private static final String SERVO_NAME = "turret";
    private static final String ENCODER_NAME = "turretEncoder";

    // REV Through Bore (8192 counts per turn) geared 10T to 44T: 4.4 encoder turns per turret turn.
    private static final double TICKS_PER_DEGREE = 8192.0 * (44.0 / 10.0) / 360.0;
    private static final double DEADBAND = 0.05;

    private CRServo servo;
    private String whereConfigured = "";
    private DcMotor encoder;
    private String problem = "";
    private double maxPower = 0.3;
    private int zeroTicks;

    @Override
    public void init() {
        servo = hardwareMap.tryGet(CRServo.class, SERVO_NAME);
        if (servo == null) {
            Servo positional = hardwareMap.tryGet(Servo.class, SERVO_NAME);
            problem = positional != null
                    ? "\"turret\" is set up as a regular Servo. Change it to Continuous Rotation Servo."
                    : "No \"turret\" in the robot config. Add it as a Continuous Rotation Servo.";
        } else {
            servo.setPower(0);
            // Which hub and servo port the CONFIG says the turret is on. The code can't tell
            // whether a cable is physically plugged in there, so check the hub against this.
            whereConfigured = servo.getConnectionInfo() + " | servo port " + servo.getPortNumber();
        }

        encoder = hardwareMap.tryGet(DcMotor.class, ENCODER_NAME);
        if (encoder != null) zeroTicks = encoder.getCurrentPosition();
    }

    @Override
    public void init_loop() {
        if (!problem.isEmpty()) {
            telemetry.addLine(problem);
        } else {
            telemetry.addLine("Ready. Press START, then use the right stick. Watch the wires.");
            showWhereConfigured();
        }
        telemetry.addData("Encoder", encoder == null ? "not configured (optional)"
                : "found on " + encoder.getConnectionInfo());
        telemetry.update();
    }

    private void showWhereConfigured() {
        telemetry.addData("Turret in config", "YES");
        telemetry.addData("Config says it's on", whereConfigured);
        telemetry.addData("Servo port power", servo.getController().getPwmStatus());
        telemetry.addLine("The code can't see the cable itself. Check the turret cable is in that");
        telemetry.addLine("exact port on that hub, black/brown wire toward the hub's outer edge.");
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) maxPower += 0.1;
        if (gamepad1.dpadDownWasPressed()) maxPower -= 0.1;
        maxPower = Math.max(0.1, Math.min(1.0, maxPower));
        if (encoder != null && gamepad1.aWasPressed()) zeroTicks = encoder.getCurrentPosition();

        double stick = gamepad1.right_stick_x;
        double power = Math.abs(stick) > DEADBAND ? stick * maxPower : 0;
        if (servo != null) servo.setPower(power);

        if (!problem.isEmpty()) telemetry.addLine(problem);
        else telemetry.addData("Config says it's on", whereConfigured);
        telemetry.addData("Servo power", "%.2f", power);
        telemetry.addData("Max power (D-pad up/down)", "%.1f", maxPower);
        if (encoder != null) {
            int ticks = encoder.getCurrentPosition() - zeroTicks;
            telemetry.addData("Encoder ticks", ticks);
            telemetry.addData("Turret angle (A zeroes)", "%.1f deg", ticks / TICKS_PER_DEGREE);
        } else {
            telemetry.addData("Encoder", "not configured (optional)");
        }
        telemetry.addLine("Right stick L/R turns. Let go before any wire gets tight.");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (servo != null) servo.setPower(0);
    }
}