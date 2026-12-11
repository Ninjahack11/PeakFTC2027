package org.firstinspires.ftc.teamcode.pedro;

// Tuning values from the team's Oct 24, 2026 tuning session (shared in the Peak ftc chat).
// Re-tune with AutoTune (Tuning.java) if the drivetrain or odometry pods change.

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("FL");
                c.frontRightName.set("FR");
                c.backLeftName.set("BL");
                c.backRightName.set("BR");

                c.frontLeftDirection.set(
                        DcMotorSimple.Direction.REVERSE
                );

                c.frontRightDirection.set(
                        DcMotorSimple.Direction.FORWARD
                );

                c.backLeftDirection.set(
                        DcMotorSimple.Direction.REVERSE
                );

                c.backRightDirection.set(
                        DcMotorSimple.Direction.FORWARD
                );
            }
    );

    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set("pinpoint");

                c.podType.set(
                        GoBildaPinpointDriver.GoBildaOdometryPods
                                .goBILDA_4_BAR_POD
                );

                c.xPodOffset.set(-0.7516892500749724);
                c.yPodOffset.set(0.9144767250601701);

                c.xPodDirection.set(
                        GoBildaPinpointDriver.EncoderDirection.REVERSED
                );

                c.yPodDirection.set(
                        GoBildaPinpointDriver.EncoderDirection.REVERSED
                );

                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
            }
    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward =
                        Controller.proportional(
                                0.206956650716346
                        );

                Controller secondaryTranslationalForward =
                        Controller.proportional(
                                0.07646495245613555
                        );

                Controller primaryTranslationalLateral =
                        Controller.proportional(
                                0.2522772742189007
                        );

                Controller secondaryTranslationalLateral =
                        Controller.proportional(
                                0.09320971185096642
                        );

                c.forwardTranslational.set(
                        Controller
                                .piecewise(
                                        secondaryTranslationalForward
                                )
                                .put(
                                        2.5,
                                        primaryTranslationalForward
                                )
                );

                c.strafeTranslational.set(
                        Controller
                                .piecewise(
                                        secondaryTranslationalLateral
                                )
                                .put(
                                        2.5,
                                        primaryTranslationalLateral
                                )
                );

                c.coast.set(
                        Controller.proportionalFeedforward(
                                0.012882927473408688
                        )
                );

                c.brake.set(
                        Controller.proportionalFeedforward(
                                0.010950488352397385
                        )
                );

                c.headingFeedback.set(
                        Controller.proportional(
                                4.104384059011723
                        )
                );

                c.headingBrakeCoefficients.set(
                        Vector2D.cartesian(
                                0.04571339174770824,
                                0.005626335962715225
                        )
                );

                c.linearBrakeCoefficients.set(
                        Matrix.diag(
                                0.07248557031827228,
                                0.03934003109525977
                        )
                );

                c.quadraticBrakeCoefficients.set(
                        Matrix.diag(
                                0.0011390754640055244,
                                0.0019276553844325588
                        )
                );

                c.maxAchievableForwardVelocity.set(
                        82.32997642339862
                );

                c.maxAchievableStrafeVelocity.set(
                        69.1603560744982
                );

                c.naturalForwardDeceleration.set(
                        43.21211188228588
                );

                c.naturalStrafeDeceleration.set(
                        64.48947429959114
                );
            }
    );

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(
                        hardwareMap,
                        localizerConfig
                ),
                new Mecanum(
                        hardwareMap,
                        drivetrainConfig
                ),
                new Foresight(
                        foresightConfig
                )
        );
    }
}
