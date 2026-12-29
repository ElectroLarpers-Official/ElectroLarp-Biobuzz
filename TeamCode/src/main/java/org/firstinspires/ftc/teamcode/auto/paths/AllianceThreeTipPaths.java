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
        return new Poses(a).start;
    }

    public static Path shootPreload(Alliance a) {
        Poses p = new Poses(a);
        return line(p.start, p.shootPreloadEnd).constant(p.shootPreloadEnd);
    }

    public static Path approachPartnerPollen(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.shootPreloadEnd, p.approachPartnerPollenCP, p.approachPartnerPollenEnd).constant(p.approachPartnerPollenEnd);
    }

    public static Path intakePartnerPollen(Alliance a) {
        Poses p = new Poses(a);
        return line(p.approachPartnerPollenEnd, p.intakePartnerPollenEnd).constant(p.intakePartnerPollenEnd);
    }

    public static Path backUpFromPartner(Alliance a) {
        Poses p = new Poses(a);
        return line(p.intakePartnerPollenEnd, p.backUpFromPartnerEnd).constant(p.backUpFromPartnerEnd);
    }

    public static Path shootPartnerPollen(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.backUpFromPartnerEnd, p.shootPartnerPollenCP1, p.shootPartnerPollenCP2,
                p.shootPartnerPollenCP3, p.shootPartnerPollenCP4, p.shootPartnerPollenEnd)
                .constant(p.shootPartnerPollenEnd);
    }

    public static Path intakeTopFlower(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.shootPartnerPollenEnd, p.intakeTopFlowerCP, p.intakeTopFlowerEnd).constant(p.intakeTopFlowerEnd);
    }

    public static Path approachLeftFlower(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.intakeTopFlowerEnd, p.approachLeftFlowerCP1, p.approachLeftFlowerCP2,
                p.approachLeftFlowerCP3, p.approachLeftFlowerCP4, p.approachLeftFlowerEnd)
                .heading(Interpolator.piecewise()
                        .until(0.84, Interpolator.constant(p.intakeTopFlowerEnd))
                        .until(1, Interpolator.linear(p.intakeTopFlowerEnd, p.approachLeftFlowerEnd)));
    }

    public static Path intakeLeftFlower(Alliance a) {
        Poses p = new Poses(a);
        return line(p.approachLeftFlowerEnd, p.intakeLeftFlowerEnd).constant(p.intakeLeftFlowerEnd);
    }

    public static Path shootLeftFlower(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.intakeLeftFlowerEnd, p.shootLeftFlowerCP, p.shootLeftFlowerEnd)
                .heading(Interpolator.piecewise()
                        .until(0.2, Interpolator.constant(p.intakeLeftFlowerEnd))
                        .until(0.9, Interpolator.linear(p.intakeLeftFlowerEnd, p.shootLeftFlowerEnd))
                        .until(1, Interpolator.constant(p.shootLeftFlowerEnd)));
    }

    public static Path intakeGarden(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.shootLeftFlowerEnd, p.intakeGardenCP, p.intakeGardenEnd).constant(p.intakeGardenEnd);
    }

    public static Path shootGarden(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.intakeGardenEnd, p.shootGardenCP, p.shootGardenEnd).constant(p.shootGardenEnd);
    }

    public static Path approachPartner(Alliance a) {
        Poses p = new Poses(a);
        return line(p.shootGardenEnd, p.approachPartnerEnd).constant(p.approachPartnerEnd);
    }

    public static Path pushPartner(Alliance a) {
        Poses p = new Poses(a);
        return line(p.approachPartnerEnd, p.pushPartnerEnd).constant(p.pushPartnerEnd);
    }

    private static final class Poses {
        final Pose start;
        final Pose shootPreloadEnd;
        final Pose approachPartnerPollenCP;
        final Pose approachPartnerPollenEnd;
        final Pose intakePartnerPollenEnd;
        final Pose backUpFromPartnerEnd;
        final Pose shootPartnerPollenCP1;
        final Pose shootPartnerPollenCP2;
        final Pose shootPartnerPollenCP3;
        final Pose shootPartnerPollenCP4;
        final Pose shootPartnerPollenEnd;
        final Pose intakeTopFlowerCP;
        final Pose intakeTopFlowerEnd;
        final Pose approachLeftFlowerCP1;
        final Pose approachLeftFlowerCP2;
        final Pose approachLeftFlowerCP3;
        final Pose approachLeftFlowerCP4;
        final Pose approachLeftFlowerEnd;
        final Pose intakeLeftFlowerEnd;
        final Pose shootLeftFlowerCP;
        final Pose shootLeftFlowerEnd;
        final Pose intakeGardenCP;
        final Pose intakeGardenEnd;
        final Pose shootGardenCP;
        final Pose shootGardenEnd;
        final Pose approachPartnerEnd;
        final Pose pushPartnerEnd;

        Poses(Alliance a) {
            PoseFactory f = poses(a);

            start = f.of(34, 7, 90);
            shootPreloadEnd = f.of(30, 32, 90);

            approachPartnerPollenCP = f.of(30, 60, 0);
            approachPartnerPollenEnd = f.of(8, 60, 90);
            intakePartnerPollenEnd = f.of(7.5, 68, 90);
            backUpFromPartnerEnd = f.of(7.5, 61, 90);
            shootPartnerPollenCP1 = f.of(44, 60.7, 0);
            shootPartnerPollenCP2 = f.of(35.4, 77.3, 0);
            shootPartnerPollenCP3 = f.of(15.2, 85.2, 0);
            shootPartnerPollenCP4 = f.of(37.1, 111.4, 0);
            shootPartnerPollenEnd = f.of(44, 113, 90);

            intakeTopFlowerCP = f.of(46.5, 119, 0);
            intakeTopFlowerEnd = f.of(46.5, 125.5, 90);

            approachLeftFlowerCP1 = f.of(35.4, 99.3, 0);
            approachLeftFlowerCP2 = f.of(21.1, 110.7, 0);
            approachLeftFlowerCP3 = f.of(41.8, 59.8, 0);
            approachLeftFlowerCP4 = f.of(25.3, 49.5, 0);
            approachLeftFlowerEnd = f.of(27, 48, 180);
            intakeLeftFlowerEnd = f.of(14.5, 48, 180);
            shootLeftFlowerCP = f.of(28, 48, 0);
            shootLeftFlowerEnd = f.of(16, 28, 270);

            intakeGardenCP = f.of(6.5, 22, 0);
            intakeGardenEnd = f.of(6.5, 10, 270);
            shootGardenCP = f.of(6.5, 22, 0);
            shootGardenEnd = f.of(16, 28, 270);

            approachPartnerEnd = f.of(13, 62, 270);
            pushPartnerEnd = f.of(13, 93, 270);
        }
    }
}
