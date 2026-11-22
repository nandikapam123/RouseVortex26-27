package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Standalone test for the shooter, intake and ball blocker. Uses no other file in the project.
 *
 *   A (Cross)          shooter on/off (starts at 0.60)
 *   B (Circle)         intake on/off
 *   X (Square)         ball blocker open/closed
 *   triangle y reverse
 *   D-pad up / down    shooter speed +0.05 / -0.05
 *   D-pad right / left intake speed  +0.05 / -0.05
 *
 * Config: "pm" (motor, flywheel), "intake" (motor), "blocker" (servo).
 */
@TeleOp(name = "Shooter + Intake Test", group = "Motor Tests")
public class ShooterIntakeTest extends OpMode {
    private static final String SHOOTER_NAME = "pm";
    private static final String INTAKE_NAME = "intake";
    private static final String BLOCKER_NAME = "blocker";

    private static final double SHOOTER_START_POWER = 0.60;
    private static final double INTAKE_START_POWER = 0.80;
    private static final double STEP = 0.05;

    // goBILDA 2000 Series dual mode servo: 300 degrees with a 500-2500 us signal.
    private static final double BLOCKER_RANGE_DEG = 300;
    private static final double BLOCKER_CLOSED_DEG = 90;
    private static final double BLOCKER_OPEN_DEG = 180;

    private DcMotor shooter;
    private DcMotor intake;
    private Servo blocker;

    private double shooterPower = SHOOTER_START_POWER;
    private double intakePower = INTAKE_START_POWER;
    private boolean shooterOn = false;
    private boolean intakeOn = false;
    private boolean blockerOpen = false;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotor.class, SHOOTER_NAME);
        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // flywheel coasts down
        shooter.setPower(0);

        intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        intake.setDirection(DcMotor.Direction.FORWARD); // positive = pulls pollen in
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);

        blocker = hardwareMap.get(Servo.class, BLOCKER_NAME);
        if (blocker instanceof ServoImplEx) {
            ((ServoImplEx) blocker).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        setBlocker(false); // start closed

        telemetry.addLine("Ready. Blocker closed, motors off.");
        telemetry.update();
    }

    @Override
    public void start() {
        shooterOn = false;
        intakeOn = false;
        blockerOpen = false;
    }

    @Override
    public void loop() {
        // Toggles
        if (gamepad1.aWasPressed()) shooterOn = !shooterOn;
        if (gamepad1.bWasPressed()) intakeOn = !intakeOn;
        if (gamepad1.y) {
            intake.setPower(-intakePower);
        }
        if (gamepad1.xWasPressed()) blockerOpen = !blockerOpen;

        // Speeds
        if (gamepad1.dpadUpWasPressed()) shooterPower += STEP;
        if (gamepad1.dpadDownWasPressed()) shooterPower -= STEP;
        if (gamepad1.dpadRightWasPressed()) intakePower += STEP;
        if (gamepad1.dpadLeftWasPressed()) intakePower -= STEP;
        shooterPower = clip(shooterPower);
        intakePower = clip(intakePower);

        shooter.setPower(shooterOn ? shooterPower : 0);
        intake.setPower(intakeOn ? intakePower : 0);
        setBlocker(blockerOpen);


        telemetry.addData("Shooter (X)", "%s at %.2f", shooterOn ? "ON" : "OFF", shooterPower);
        telemetry.addData("Intake (o)", "%s at %.2f", intakeOn ? "ON" : "OFF", intakePower);
        telemetry.addData("Reverse Intake (triangle)", "%s at %.2f", intakeOn ? "ON" : "OFF", intakePower);
        telemetry.addData("Blocker (□)", blockerOpen
                ? String.format("OPEN (%.0f deg)", BLOCKER_OPEN_DEG)
                : String.format("CLOSED (%.0f deg)", BLOCKER_CLOSED_DEG));
        telemetry.addLine("D-pad U/D: shooter speed | D-pad R/L: intake speed");
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setPower(0);
        intake.setPower(0);
    }

    private void setBlocker(boolean open) {
        double deg = open ? BLOCKER_OPEN_DEG : BLOCKER_CLOSED_DEG;
        blocker.setPosition(deg / BLOCKER_RANGE_DEG);
    }

    private static double clip(double power) {
        return Math.max(0, Math.min(1, power));
    }
}