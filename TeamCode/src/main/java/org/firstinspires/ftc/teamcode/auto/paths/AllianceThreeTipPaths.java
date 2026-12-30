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
    private static final double GARDEN_STALL_X_IN = 2;

    private static PoseFactory poses(Alliance a) {
        PoseFactory factory = PoseFactory.degrees();
        return a == Alliance.BLUE ? factory.mirrorX(MIRROR_LINE).mirrorY(MIRROR_LINE) : factory;
    }

    public static Pose startPose(Alliance a) {
        return new Poses(a).start;
    }

    public static Pose partnerApproach(Alliance a) {
        return new Poses(a).approachPartnerPollenEnd;
    }

    public static Pose partnerPollen(Alliance a) {
        return new Poses(a).intakePartnerPollenEnd;
    }

    public static Pose partnerBackUp(Alliance a) {
        return new Poses(a).backUpFromPartnerEnd;
    }

    public static Pose lowerFlower(Alliance a) {
        return new Poses(a).intakeLowerFlowerEnd;
    }

    public static Pose gardenApproach(Alliance a) {
        return new Poses(a).approachGardenEnd;
    }

    public static Pose garden(Alliance a) {
        return new Poses(a).intakeGardenEnd;
    }

    public static Pose partnerPush(Alliance a) {
        return new Poses(a).approachPartnerEnd;
    }

    public static Pose parked(Alliance a) {
        return new Poses(a).pushPartnerEnd;
    }

    public static Path shootPreload(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return line(from, p.shootPreloadEnd).constant(p.shootPreloadEnd);
    }

    public static Path approachPartnerPollen(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return curve(from, p.approachPartnerPollenCP, p.approachPartnerPollenEnd).constant(p.approachPartnerPollenEnd);
    }

    public static Path intakePartnerPollen(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return line(from, p.intakePartnerPollenEnd).constant(p.intakePartnerPollenEnd);
    }

    public static Path backUpFromPartner(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return line(from, p.backUpFromPartnerEnd).constant(p.backUpFromPartnerEnd);
    }

    public static Path shootPartnerPollen(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return curve(from, p.shootPartnerPollenCP1, p.shootPartnerPollenCP2,
                p.shootPartnerPollenCP3, p.shootPartnerPollenCP4, p.shootPartnerPollenEnd)
                .constant(p.shootPartnerPollenEnd);
    }

    public static Path intakeTopFlower(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return curve(from, p.intakeTopFlowerCP, p.intakeTopFlowerEnd).constant(p.intakeTopFlowerEnd);
    }

    public static Path approachLowerFlower(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return curve(from, p.approachLowerFlowerCP1, p.approachLowerFlowerCP2,
                p.approachLowerFlowerCP3, p.approachLowerFlowerCP4, p.approachLowerFlowerEnd)
                .heading(Interpolator.piecewise()
                        .until(0.84, Interpolator.constant(p.intakeTopFlowerEnd))
                        .until(1, Interpolator.linear(p.intakeTopFlowerEnd, p.approachLowerFlowerEnd)));
    }

    public static Path intakeLowerFlower(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return line(from, p.intakeLowerFlowerEnd).constant(p.intakeLowerFlowerEnd);
    }

    public static Path shootLowerFlower(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return curve(from, p.shootLowerFlowerCP, p.shootLowerFlowerEnd).constant(p.shootLowerFlowerEnd);
    }

    public static Path approachGarden(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return curve(from, p.approachGardenCP, p.approachGardenEnd)
                .heading(Interpolator.piecewise()
                        .until(0.7, Interpolator.linear(p.shootLowerFlowerEnd, p.approachGardenEnd))
                        .until(1, Interpolator.constant(p.approachGardenEnd)));
    }

    public static Path intakeGarden(Alliance a, Pose from) {
        Poses p = new Poses(a);
        double plannedX = Math.abs(p.approachGardenEnd.x() - p.intakeGardenEnd.x());
        boolean stalledShort = Math.abs(from.x() - p.intakeGardenEnd.x()) > plannedX + GARDEN_STALL_X_IN;
        Pose end = stalledShort
                ? new Pose(from.x(), p.intakeGardenEnd.y(), p.intakeGardenEnd.heading())
                : p.intakeGardenEnd;
        return line(from, end).constant(end);
    }

    public static Path shootGarden(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return curve(from, p.shootGardenCP, p.shootGardenEnd).constant(p.shootGardenEnd);
    }

    public static Path approachPartner(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return line(from, p.approachPartnerEnd).constant(p.approachPartnerEnd);
    }

    public static Path pushPartner(Alliance a, Pose from) {
        Poses p = new Poses(a);
        return line(from, p.pushPartnerEnd).constant(p.pushPartnerEnd);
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
        final Pose approachGardenCP;
        final Pose approachGardenEnd;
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
            approachLowerFlowerCP4 = f.of(28.3, 49.5, 0);
            approachLowerFlowerEnd = f.of(30, 48, 180);
            intakeLowerFlowerEnd = f.of(14.5, 48, 180);
            shootLowerFlowerCP = f.of(28, 48, 0);
            shootLowerFlowerEnd = f.of(39.5, 25, 180);

            approachGardenCP = f.of(13, 34, 0);
            approachGardenEnd = f.of(10, 28, 270);
            intakeGardenEnd = f.of(6.5, 8, 270);
            shootGardenCP = f.of(6.5, 28, 0);
            shootGardenEnd = f.of(39.5, 25, 270);

            approachPartnerEnd = f.of(13, 62, 270);
            pushPartnerEnd = f.of(13, 93, 270);
        }
    }
}
