package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Shooter {
    static final double SHOOTER_POWER = 0.75;
    static final double GATE_CLOSED_DEG = 90.0;
    static final double GATE_OPEN_DEG = 180.0;
    static final String MOTOR_NAME = "pm";

    private final DcMotor motor;

    public Shooter(HardwareMap hardwareMap) {
        this(hardwareMap.get(DcMotor.class, MOTOR_NAME));
    }

    Shooter(DcMotor motor) {
        this.motor = motor;
        motor.setPower(0);
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    void setPower(double power) {
        motor.setPower(power);
    }

    public void stop() {
        setPower(0);
    }
}