package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static com.pedropathing.ivy.commands.Commands.instant;

/**
 * Intake/transfer motor. Shared by Auton and the driver TeleOp so both use the same
 * hardware name and speeds.
 *
 * Motor: goBILDA 5203 Yellow Jacket (1620 RPM), config name "intake". It runs both the
 *        intake and the transfer; positive power pulls pollen in.
 */
public class Intake {
    public static final String MOTOR_NAME = "intake";

    public static final double FULL_POWER = 1.0;
    // PLACEHOLDER: "slowed down" speed between pickups and shots. Tune on the robot.
    public static final double SLOW_POWER = 0.3;

    private final DcMotor motor;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, MOTOR_NAME);
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    // ===================== Direct control (TeleOp) =====================
    public void setPower(double power) {
        motor.setPower(power);
    }

    // ===================== Commands (Auton) =====================
    public Command full() {
        return instant(() -> setPower(FULL_POWER));
    }

    public Command slow() {
        return instant(() -> setPower(SLOW_POWER));
    }

    public Command stopCommand() {
        return instant(this::stop);
    }

    public void stop() {
        motor.setPower(0);
    }
}