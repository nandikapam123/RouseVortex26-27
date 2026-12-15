package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rf");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pin");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-0.9452713192917231);
        c.yPodOffset.set(0.5981741552277813);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3592928385805512);
                Controller secondaryTranslationalForward = Controller.proportional(0.13274910337405224);
                Controller primaryTranslationalLateral = Controller.proportional(0.5139249297072043);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1898815291997783);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014140301661051192));
                c.brake.set(Controller.proportionalFeedforward(0.012019256411893513));

                c.headingFeedback.set(Controller.proportional(6.6808696428369645));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.046823188812206804, 0.009551336003386613));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10814762174146601, 0.07071892480028011));
                c.quadraticBrakeCoefficients.set(Matrix.diag(9.387224364799569E-4, 0.0013880573193564634));

                c.maxAchievableForwardVelocity.set(63.392931303803856);
                c.maxAchievableStrafeVelocity.set(52.29557532760614);
                c.naturalForwardDeceleration.set(36.774407535790694);
                c.naturalStrafeDeceleration.set(69.15035632458726);
            }
    );
    static GoBildaPinpointDriver getPinpoint(HardwareMap hardwareMap) {
        return hardwareMap.tryGet(GoBildaPinpointDriver.class, localizerConfig.name.get());
    }
    static boolean hasValidPose(GoBildaPinpointDriver pinpoint, Pose pose) {
        return pinpoint != null && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && pose != null && Double.isFinite(pose.x())
                && Double.isFinite(pose.y()) && Double.isFinite(pose.heading());
    }
    public static Follower create(HardwareMap hardwareMap) {
        // Bulk caching: read each hub's motor/encoder data once per loop instead of one
        // request per read. AUTO is safe: it refreshes on its own when a value is read twice.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}