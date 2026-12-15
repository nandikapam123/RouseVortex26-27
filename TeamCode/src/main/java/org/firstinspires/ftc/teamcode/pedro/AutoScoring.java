package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Auton shooting, the same way R2 does it in TeleOp.
 *   spinUp()       flywheel on (do this early so it is at speed when the robot arrives)
 *   feed(true)     blocker open + transfer at full power: the balls go out
 *   stop()         flywheel and transfer off, blocker closed
 *
 * Uses the same blocker angles as TeleOp (Shooter.GATE_CLOSED_DEG / GATE_OPEN_DEG) with the
 * same full 300-degree servo range, so tuning them in Shooter.java fixes both.
 * Any missing part is skipped, and the screen says which one.
 */
final class AutoScoring {
    static final String BLOCKER_NAME = "blocker";
    private static final double SERVO_RANGE_DEG = 300.0;

    private final Servo blocker;
    private final Shooter shooter;
    private final Intake intake;
    private String status;

    AutoScoring(HardwareMap hardwareMap) {
        blocker = hardwareMap.tryGet(Servo.class, BLOCKER_NAME);
        if (blocker instanceof ServoImplEx) {
            ((ServoImplEx) blocker).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        DcMotor flywheel = hardwareMap.tryGet(DcMotor.class, Shooter.MOTOR_NAME);
        shooter = flywheel == null ? null : new Shooter(flywheel);
        intake = hardwareMap.tryGet(DcMotor.class, Intake.MOTOR_NAME) == null ? null : new Intake(hardwareMap);
        closeBlocker();

        if (blocker == null) {
            status = "Configure a positional servo named " + BLOCKER_NAME;
        } else if (shooter == null) {
            status = "Configure shooter motor " + Shooter.MOTOR_NAME;
        } else if (intake == null) {
            status = "Configure intake motor " + Intake.MOTOR_NAME;
        } else {
            status = "Shooter, blocker and transfer configured";
        }
    }

    void spinUp() {
        if (shooter != null) shooter.setPower(Shooter.SHOOTER_POWER);
        status = "Flywheel spinning";
    }

    void feed(boolean on) {
        if (on) {
            openBlocker();
            if (intake != null) intake.setPower(Intake.FULL_POWER);   // push the balls into the flywheel
            status = "Shooting: blocker open, transfer running";
        } else {
            closeBlocker();
            if (intake != null) intake.stop();
        }
    }

    void showStatus(Telemetry telemetry) {
        telemetry.addData("Auto shooting", status);
    }

    void stop() {
        closeBlocker();
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
        status = "Stopped";
    }

    private void openBlocker() {
        if (blocker != null) blocker.setPosition(Shooter.GATE_OPEN_DEG / SERVO_RANGE_DEG);
    }

    private void closeBlocker() {
        if (blocker != null) blocker.setPosition(Shooter.GATE_CLOSED_DEG / SERVO_RANGE_DEG);
    }
}