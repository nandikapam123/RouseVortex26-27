package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;

final class AutoScoring {
    // Set these to the measured positions for the installed blocker horn.
    static final String BLOCKER_NAME = "blocker";
    static final double BLOCKER_CLOSED = Double.NaN;
    static final double BLOCKER_OPEN = Double.NaN;

    private static final double SPIN_UP_SECONDS = 1.0;
    private static final double FEED_SECONDS = 1.5;

    private enum Stage { READY, SPINNING_UP, FEEDING, DONE }

    private final Servo blocker;
    private final Shooter shooter;
    private Stage stage = Stage.DONE;
    private double stageStarted;
    private String status;

    AutoScoring(HardwareMap hardwareMap) {
        blocker = hardwareMap.tryGet(Servo.class, BLOCKER_NAME);
        DcMotor motor = hardwareMap.tryGet(DcMotor.class, "pm");
        shooter = motor == null ? null : new Shooter(motor);
        boolean positionsConfigured = validPosition(BLOCKER_CLOSED) && validPosition(BLOCKER_OPEN)
                && BLOCKER_CLOSED != BLOCKER_OPEN;
        closeBlocker();
        if (blocker == null) {
            status = "Configure a positional servo named " + BLOCKER_NAME;
        } else if (!positionsConfigured) {
            status = "Set the blocker open and closed positions in AutoScoring.java";
        } else if (shooter == null) {
            status = "Configure shooter motor " + "pm";
        } else {
            stage = Stage.READY;
            status = "Shooter and blocker configured";
        }
    }

    void update(double elapsed, Telemetry telemetry) {
        switch (stage) {
            case READY:
                shooter.setPower(Shooter.SHOOTER_POWER);
                stageStarted = elapsed;
                stage = Stage.SPINNING_UP;
                status = "Spinning up with blocker closed";
                break;
            case SPINNING_UP:
                if (elapsed - stageStarted >= SPIN_UP_SECONDS) {
                    blocker.setPosition(BLOCKER_OPEN);
                    stageStarted = elapsed;
                    stage = Stage.FEEDING;
                    status = "Blocker open";
                }
                break;
            case FEEDING:
                if (elapsed - stageStarted >= FEED_SECONDS) {
                    stop();
                    status = "Feed window complete";
                }
                break;
            case DONE:
                break;
        }
        showStatus(telemetry);
    }

    void showStatus(Telemetry telemetry) {
        telemetry.addData("Auto shooting", status);
    }

    void stop() {
        stage = Stage.DONE;
        closeBlocker();
        if (shooter != null) shooter.stop();
    }

    private void closeBlocker() {
        if (blocker != null && validPosition(BLOCKER_CLOSED)) blocker.setPosition(BLOCKER_CLOSED);
    }

    private static boolean validPosition(double position) {
        return Double.isFinite(position) && position >= 0.0 && position <= 1.0;
    }
}
