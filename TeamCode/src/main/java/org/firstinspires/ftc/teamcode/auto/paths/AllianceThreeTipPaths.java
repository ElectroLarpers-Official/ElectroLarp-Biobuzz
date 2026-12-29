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

    public static Path approachLowerFlower(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.intakeTopFlowerEnd, p.approachLowerFlowerCP1, p.approachLowerFlowerCP2,
                p.approachLowerFlowerCP3, p.approachLowerFlowerCP4, p.approachLowerFlowerEnd)
                .heading(Interpolator.piecewise()
                        .until(0.84, Interpolator.constant(p.intakeTopFlowerEnd))
                        .until(1, Interpolator.linear(p.intakeTopFlowerEnd, p.approachLowerFlowerEnd)));
    }

    public static Path intakeLowerFlower(Alliance a) {
        Poses p = new Poses(a);
        return line(p.approachLowerFlowerEnd, p.intakeLowerFlowerEnd).constant(p.intakeLowerFlowerEnd);
    }

    public static Path shootLowerFlower(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.intakeLowerFlowerEnd, p.shootLowerFlowerCP, p.shootLowerFlowerEnd)
                .heading(Interpolator.piecewise()
                        .until(0.2, Interpolator.constant(p.intakeLowerFlowerEnd))
                        .until(0.9, Interpolator.linear(p.intakeLowerFlowerEnd, p.shootLowerFlowerEnd))
                        .until(1, Interpolator.constant(p.shootLowerFlowerEnd)));
    }

    public static Path intakeGarden(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.shootLowerFlowerEnd, p.intakeGardenCP, p.intakeGardenEnd).constant(p.intakeGardenEnd);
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
        final Pose approachLowerFlowerCP1;
        final Pose approachLowerFlowerCP2;
        final Pose approachLowerFlowerCP3;
        final Pose approachLowerFlowerCP4;
        final Pose approachLowerFlowerEnd;
        final Pose intakeLowerFlowerEnd;
        final Pose shootLowerFlowerCP;
        final Pose shootLowerFlowerEnd;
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

            approachLowerFlowerCP1 = f.of(35.4, 99.3, 0);
            approachLowerFlowerCP2 = f.of(21.1, 110.7, 0);
            approachLowerFlowerCP3 = f.of(41.8, 59.8, 0);
            approachLowerFlowerCP4 = f.of(25.3, 49.5, 0);
            approachLowerFlowerEnd = f.of(27, 48, 180);
            intakeLowerFlowerEnd = f.of(14.5, 48, 180);
            shootLowerFlowerCP = f.of(28, 48, 0);
            shootLowerFlowerEnd = f.of(16, 28, 270);

            intakeGardenCP = f.of(6.5, 22, 0);
            intakeGardenEnd = f.of(6.5, 10, 270);
            shootGardenCP = f.of(6.5, 22, 0);
            shootGardenEnd = f.of(16, 28, 270);

            approachPartnerEnd = f.of(13, 62, 270);
            pushPartnerEnd = f.of(13, 93, 270);
        }
    }
}
