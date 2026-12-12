package org.firstinspires.ftc.teamcode.pedro;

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

                c.xPodOffset.set(6.331834567813423);
                c.yPodOffset.set(-4.815085103192668);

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
                                0.15517974579355726
                        );

                Controller secondaryTranslationalForward =
                        Controller.proportional(
                                0.057334769591545
                        );

                Controller primaryTranslationalLateral =
                        Controller.proportional(
                                0.22812139300221168
                        );

                Controller secondaryTranslationalLateral =
                        Controller.proportional(
                                0.08428475919843348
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
                                0.01742968402596524
                        )
                );

                c.brake.set(
                        Controller.proportionalFeedforward(
                                0.014815231422070455
                        )
                );

                c.headingFeedback.set(
                        Controller.proportional(
                                3.179741769888915
                        )
                );

                c.headingBrakeCoefficients.set(
                        Vector2D.cartesian(
                                0.04025800867618222,
                                0.004856191901190041
                        )
                );

                c.linearBrakeCoefficients.set(
                        Matrix.diag(
                                0.04660956073941587,
                                0.039966544358946164
                        )
                );

                c.quadraticBrakeCoefficients.set(
                        Matrix.diag(
                                0.001199156147103949,
                                0.0015587316569676104
                        )
                );

                c.maxAchievableForwardVelocity.set(
                        58.46359637556553
                );

                c.maxAchievableStrafeVelocity.set(
                        50.919329143345415
                );

                c.naturalForwardDeceleration.set(
                        38.46509034530502
                );

                c.naturalStrafeDeceleration.set(
                        55.35061271204431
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