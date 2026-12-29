package org.firstinspires.ftc.teamcode.auto.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import org.firstinspires.ftc.teamcode.util.Alliance;

public final class AllianceThreeTipPaths {
    private AllianceThreeTipPaths() {}

    private static final double MIRROR_LINE = 70.75;

    private static PoseFactory poses(Alliance a) {
        PoseFactory factory = PoseFactory.degrees();
        return a == Alliance.BLUE ? factory.mirrorX(MIRROR_LINE).mirrorY(MIRROR_LINE) : factory;
    }

    public static Pose startPose(Alliance a) {
        return poses(a).of(34, 7, 90);
    }

    public static Path leaveAndSpinUp(Alliance a) {
        PoseFactory f = poses(a);
        Pose end = f.of(30, 32, 90);
        return line(f.of(34, 7, 90), end).constant(end);
    }

    public static Path underPartner(Alliance a) {
        PoseFactory f = poses(a);
        Pose end = f.of(8, 60, 90);
        return curve(f.of(30, 32, 90), f.of(30, 60, 0), end).constant(end);
    }

    public static Path collectPartner(Alliance a) {
        PoseFactory f = poses(a);
        Pose end = f.of(7.5, 68, 90);
        return line(f.of(8, 60, 90), end).constant(end);
    }

    public static Path backOffPartner(Alliance a) {
        PoseFactory f = poses(a);
        Pose end = f.of(7.5, 61, 90);
        return line(f.of(7.5, 68, 90), end).constant(end);
    }

    public static Path toFarShot(Alliance a) {
        PoseFactory f = poses(a);
        Pose end = f.of(44, 113, 90);
        return curve(f.of(7.5, 61, 90), f.of(44, 60.7, 0), f.of(35.4, 77.3, 0), f.of(15.2, 85.2, 0), f.of(37.1, 111.4, 0), end).constant(end);
    }

    public static Path intoTopFlower(Alliance a) {
        PoseFactory f = poses(a);
        Pose end = f.of(46.5, 125.5, 90);
        return curve(f.of(44, 113, 90), f.of(46.5, 119, 0), end).constant(end);
    }

    public static Path toLeftFlower(Alliance a) {
        PoseFactory f = poses(a);
        Pose from = f.of(46.5, 125.5, 90);
        Pose end = f.of(27, 48, 180);
        return curve(from, f.of(35.4, 99.3, 0), f.of(21.1, 110.7, 0), f.of(41.8, 59.8, 0), f.of(25.3, 49.5, 0), end)
                .heading(Interpolator.piecewise()
                        .until(0.84, Interpolator.constant(from))
                        .until(1, Interpolator.linear(from, end)));
    }

    public static Path intoLeftFlower(Alliance a) {
        PoseFactory f = poses(a);
        Pose end = f.of(14.5, 48, 180);
        return line(f.of(27, 48, 180), end).constant(end);
    }

    public static Path toNearShot(Alliance a) {
        PoseFactory f = poses(a);
        Pose from = f.of(14.5, 48, 180);
        Pose end = f.of(16, 28, 270);
        return curve(from, f.of(28, 48, 0), end)
                .heading(Interpolator.piecewise()
                        .until(0.2, Interpolator.constant(from))
                        .until(0.9, Interpolator.linear(from, end))
                        .until(1, Interpolator.constant(end)));
    }

    public static Path intoGarden(Alliance a) {
        PoseFactory f = poses(a);
        Pose end = f.of(6.5, 10, 270);
        return curve(f.of(16, 28, 270), f.of(6.5, 22, 0), end).constant(end);
    }

    public static Path toLastShot(Alliance a) {
        PoseFactory f = poses(a);
        Pose end = f.of(16, 28, 270);
        return curve(f.of(6.5, 10, 270), f.of(6.5, 22, 0), end).constant(end);
    }

    public static Path toPartner(Alliance a) {
        PoseFactory f = poses(a);
        Pose end = f.of(13, 62, 270);
        return line(f.of(16, 28, 270), end).constant(end);
    }

    public static Path pushPartner(Alliance a) {
        PoseFactory f = poses(a);
        Pose end = f.of(13, 93, 270);
        return line(f.of(13, 62, 270), end).constant(end);
    }
}
