package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;

import org.electrolightsftc.pulse.electropathing.PulseFollower;
import org.electrolightsftc.pulse.electropathing.smart.SmartConfig;
import org.electrolightsftc.pulse.electropathing.smart.SmartEvent;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Biobuzz settings for Pulse smart paths (paths wrapped in {@code SmartPaths.smart(...)}: back up and
 * retry once when stuck, then plan B or skip). The library defaults are generic; these are this
 * robot's choices, on Panels. {@link #apply()} copies them into {@link SmartConfig} (cheap, call it
 * every loop so Panels edits apply live).
 */
@Configurable
public final class SmartPathing {
    /** Back-up-and-retry attempts before plan B / skip. */
    public static int RETRIES = 1;
    /** No progress for this long = stuck, ms. */
    public static double STALL_TIME_MS = 750;
    /** Back up this far before retrying, inches. */
    public static double BACKUP_IN = 6.0;
    /** Stuck this close to a leg's end counts as arrived, inches. */
    public static double ARRIVE_WITHIN_IN = 2.0;
    /** After this many seconds of auto, a stuck leg is skipped at once (no retry, no plan B) so park still happens. */
    public static double HURRY_AFTER_S = 25.0;
    /** Keep back-up points inside the field (FIELD_SIZE_IN minus FIELD_MARGIN_IN on each side). */
    public static boolean USE_FIELD_LIMITS = false;
    /** Field size in Pedro inches (ClosePaths mirrors about 70.75, so 141.5). */
    public static double FIELD_SIZE_IN = 141.5;
    /** Robot half-size plus clearance, inches. TODO measure. */
    public static double FIELD_MARGIN_IN = 9.0;
    /** Append smart events to FIRST/pulse-smart.csv on the Hub. */
    public static boolean LOG_CSV = true;

    private SmartPathing() {}

    public static void apply() {
        SmartConfig.retries = RETRIES;
        SmartConfig.stallTimeMs = STALL_TIME_MS;
        SmartConfig.backupIn = BACKUP_IN;
        SmartConfig.arriveWithinIn = ARRIVE_WITHIN_IN;
        SmartConfig.logCsv = LOG_CSV;
        if (USE_FIELD_LIMITS) {
            SmartConfig.fieldMinX = FIELD_MARGIN_IN;
            SmartConfig.fieldMinY = FIELD_MARGIN_IN;
            SmartConfig.fieldMaxX = FIELD_SIZE_IN - FIELD_MARGIN_IN;
            SmartConfig.fieldMaxY = FIELD_SIZE_IN - FIELD_MARGIN_IN;
        } else {
            SmartConfig.fieldMinX = SmartConfig.fieldMinY = Double.NaN;
            SmartConfig.fieldMaxX = SmartConfig.fieldMaxY = Double.NaN;
        }
    }

    /** Call when auto starts: after HURRY_AFTER_S, stuck legs skip straight away. */
    public static void startAutoClock(PulseFollower follower) {
        final long start = System.nanoTime();
        follower.setSmartSkipWhen(() -> (System.nanoTime() - start) / 1e9 >= HURRY_AFTER_S);
    }

    public static void telemetry(Telemetry telemetry, PulseFollower follower) {
        telemetry.addData("Smart", "%s %s (%s, retries %d)", follower.smartState(), follower.smartOutcome(),
                follower.smartLegName(), follower.smartRetriesUsed());
        SmartEvent last = follower.lastSmartEvent();
        if (last != null) telemetry.addData("Smart last", last.toString());
    }
}
