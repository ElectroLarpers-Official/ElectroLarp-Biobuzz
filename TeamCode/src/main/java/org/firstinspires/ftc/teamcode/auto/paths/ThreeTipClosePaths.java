package org.firstinspires.ftc.teamcode.auto.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import org.electrolightsftc.pulse.electropathing.PiecewiseCustom;
import org.firstinspires.ftc.teamcode.util.Alliance;

public final class ThreeTipClosePaths {
    private ThreeTipClosePaths() {}

    private static final double MIRROR_LINE = 70.75;

    public static PoseFactory poses(Alliance a) {
        PoseFactory factory = PoseFactory.degrees();
        return a == Alliance.BLUE ? factory.mirrorX(MIRROR_LINE).mirrorY(MIRROR_LINE) : factory;
    }

    public static Pose startPose(Alliance a) {
        return new Poses(a).start;
    }

    public static Path intakeFlower(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.start, p.intakeFlowerCP1, p.intakeFlowerCP2, p.intakeFlowerCP3, p.intakeFlowerEnd)
                .constant(p.intakeFlowerEnd);
    }

    public static Path intakeLoadingPollen(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.intakeFlowerEnd, p.intakeLoadingPollenCP, p.intakeLoadingPollenEnd)
                .heading(Interpolator.piecewise()
                        .until(0.4993, Interpolator.linear(p.intakeLoadingPollenTurnStart, p.intakeLoadingPollenTurnEnd))
                        .until(1, Interpolator.constant(p.intakeLoadingPollenHeading)));
    }

    public static Path shootLoadingPollen(Alliance a) {
        Poses p = new Poses(a);
        return line(p.intakeLoadingPollenEnd, p.shootLoadingPollenEnd).constant(p.shootLoadingPollenEnd);
    }

    public static Path intake2ndFlower(Alliance a) {
        Poses p = new Poses(a);
        return new PiecewiseCustom(p.shootLoadingPollenEnd)
                .curveTo(p.approachEnd, p.approachCP).constant(p.approachEnd.heading())
                .lineTo(p.goInFlowerEnd).constant(p.goInFlowerEnd.heading())
                .done()
                .toPath();
    }

    public static Path moveBackFlower(Alliance a) {
        Poses p = new Poses(a);
        return line(p.goInFlowerEnd, p.moveBackFlowerEnd).constant(p.moveBackFlowerEnd);
    }

    public static Path shootFlowerAndPrep(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.moveBackFlowerEnd, p.shootFlowerAndPrepCP, p.shootFlowerAndPrepEnd)
                .heading(Interpolator.piecewise()
                        .until(0.6625, Interpolator.linear(p.shootFlowerAndPrepTurnStart, p.shootFlowerAndPrepTurnEnd))
                        .until(1, Interpolator.constant(p.shootFlowerAndPrepHeading)));
    }

    public static Path intakeGarden(Alliance a) {
        Poses p = new Poses(a);
        return line(p.shootFlowerAndPrepEnd, p.intakeGardenEnd).constant(p.intakeGardenEnd);
    }

    public static Path park(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.intakeGardenEnd, p.parkCP1, p.parkCP2, p.parkEnd).constant(p.parkEnd);
    }

    private static final class Poses {
        final Pose start;
        final Pose intakeFlowerCP1;
        final Pose intakeFlowerCP2;
        final Pose intakeFlowerCP3;
        final Pose intakeFlowerEnd;
        final Pose intakeLoadingPollenCP;
        final Pose intakeLoadingPollenTurnStart;
        final Pose intakeLoadingPollenTurnEnd;
        final Pose intakeLoadingPollenHeading;
        final Pose intakeLoadingPollenEnd;
        final Pose shootLoadingPollenEnd;
        final Pose approachCP;
        final Pose approachEnd;
        final Pose goInFlowerEnd;
        final Pose moveBackFlowerEnd;
        final Pose shootFlowerAndPrepCP;
        final Pose shootFlowerAndPrepTurnStart;
        final Pose shootFlowerAndPrepTurnEnd;
        final Pose shootFlowerAndPrepHeading;
        final Pose shootFlowerAndPrepEnd;
        final Pose intakeGardenEnd;
        final Pose parkCP1;
        final Pose parkCP2;
        final Pose parkEnd;

        Poses(Alliance a) {
            PoseFactory f = poses(a);

            start                        = f.of(51.056, 6.558, 90);

            intakeFlowerCP1              = f.of(70.7074, 103.6863, 0);
            intakeFlowerCP2              = f.of(48.0029, 111.8894, 0);
            intakeFlowerCP3              = f.of(50.5197, 106.8923, 0);
            intakeFlowerEnd              = f.of(45, 125.5, 90);

            intakeLoadingPollenCP        = f.of(38.6179, 83.7431, 0);
            intakeLoadingPollenTurnStart = f.of(12.3377, 87.0655, 90);
            intakeLoadingPollenTurnEnd   = f.of(12.3377, 87.0655, 180);
            intakeLoadingPollenHeading   = f.of(12.3377, 87.0655, 180);
            intakeLoadingPollenEnd       = f.of(9.3, 89, 180);

            shootLoadingPollenEnd        = f.of(38.4753, 107.7191, 180);

            approachCP                   = f.of(29.0662, 83.8923, 0);
            approachEnd                  = f.of(29.5859, 51.7526, 180);
            goInFlowerEnd                = f.of(14.5, 48, 180);
            moveBackFlowerEnd            = f.of(29.23, 48, 180);

            shootFlowerAndPrepCP         = f.of(14, 27.9942, 0);
            shootFlowerAndPrepTurnStart  = f.of(14, 13.5437, 180);
            shootFlowerAndPrepTurnEnd    = f.of(14, 13.5437, 270);
            shootFlowerAndPrepHeading    = f.of(14, 13.5437, -90);
            shootFlowerAndPrepEnd        = f.of(6, 13.5437, -90);

            intakeGardenEnd              = f.of(6.75, 12.25, 270);

            parkCP1                      = f.of(23.7584, 46.7198, 0);
            parkCP2                      = f.of(6.0844, 66.1972, 0);
            parkEnd                      = f.of(8.4811, 88.9279, 270);
        }
    }
}
