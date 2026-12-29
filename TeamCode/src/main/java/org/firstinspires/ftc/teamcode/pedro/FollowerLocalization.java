package org.firstinspires.ftc.teamcode.pedro;

import org.electrolightsftc.pulse.electropathing.PulseFollower;
import org.electrolightsftc.pulse.electropathing.autotune.AutoTune;

public final class FollowerLocalization {
    private FollowerLocalization() {}

    public static void update(PulseFollower follower) {
        long start = System.nanoTime();
        follower.localizer.update();
        follower.acceleration().update(follower.velocity());
        if (AutoTune.active() == null) AutoTune.samplePose(follower.pose());
        follower.loop().record(start);
        AutoTune.loopRate(follower.loop().hz(), follower.loop().worstHz());
    }
}
