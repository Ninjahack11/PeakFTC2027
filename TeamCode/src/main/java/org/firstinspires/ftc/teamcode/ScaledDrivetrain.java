package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

import java.util.Map;

/** Wraps Pedro's drivetrain and multiplies every drive power by `scale` (0 = stopped, 1 = full speed). */
class ScaledDrivetrain implements Drivetrain {
    private final Drivetrain inner;
    volatile double scale = 0;

    ScaledDrivetrain(Drivetrain inner) { this.inner = inner; }

    @Override public void drive(DrivePowers p, boolean b) {
        inner.drive(new DrivePowers(p.forward() * scale, p.strafe() * scale, p.turn() * scale), b);
    }
    @Override public double maxScaling(DrivePowers a, DrivePowers b) { return inner.maxScaling(a, b); }
    @Override public void stop() { inner.stop(); }
    @Override public void stop(boolean b) { inner.stop(b); }
    @Override public Map<String, Object> debug() { return inner.debug(); }
    @Override public double interpolateVelocity(double a, double b, double c) { return inner.interpolateVelocity(a, b, c); }
    @Override public double interpolateAcceleration(double a, double b, double c) { return inner.interpolateAcceleration(a, b, c); }
}
