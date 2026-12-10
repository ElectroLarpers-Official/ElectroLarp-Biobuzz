package org.firstinspires.ftc.teamcode.subsystem.aim.drive;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Drive model (TeleOp only): works out where the robot will be, and how fast it will be going, a short time from
 * now, from its measured velocity and the command the drivetrain just sent to the wheels. Robot uses it so the
 * turret aims for the velocity the robot will have when the ball leaves, and so the feed starts at the right
 * moment (FeedGate.FEED_GATE). It replaced the stick blend (StickLead) on 2026-11-29.
 *
 * <p>The model, per axis in the robot's own frame (forward, strafe):
 * <pre>
 *   sticks held:      acceleration = PUSH * command - DRAG * speed - FRICTION
 *   sticks released:  acceleration =                - BRAKE_DRAG * speed - BRAKE_FRICTION   (motors in BRAKE)
 * </pre>
 * It assumes the driver keeps the sticks where they are now for the time it looks ahead. Field-centric: the
 * command is held in field directions, so a spinning robot keeps driving the same way across the field.
 *
 * <p>The numbers were fitted to driveLog_20261129_010449.csv (147 s of TeleOp, 37 brakes, 6 straight reversals).
 * Checked against that log, 0.2 s ahead: 9.5 in/s average error over all driving (19.6 in/s assuming the speed
 * stays the same), 2.1 in/s while braking with the sticks released (23 in/s). What is left is the driver moving
 * the sticks inside the time looked ahead. Strafe braking had the least data (2 clean events).
 *
 * <p>Robot feeds it: setCommand() in the TeleOp loop after the drivetrain has driven, then predict(). Autos never
 * call setCommand(), so predict() hands back the measured velocity unchanged there. No hardware and no FTC
 * classes in here.
 */
@Configurable
public final class DriveModel {
    // ---- Sticks held: acceleration = PUSH * command - DRAG * speed - FRICTION ------------------------------
    /** Forward acceleration at full forward command from rest, in/s^2. */
    public static double FORWARD_PUSH = 257;
    /** Forward speed lost per second per in/s of speed, 1/s. */
    public static double FORWARD_DRAG = 2.35;
    /** Constant forward friction, in/s^2. */
    public static double FORWARD_FRICTION = 31;
    public static double STRAFE_PUSH = 222;
    public static double STRAFE_DRAG = 3.27;
    public static double STRAFE_FRICTION = 15;

    // ---- Sticks released (drive motors at zero power, BRAKE): acceleration = -BRAKE_DRAG * speed - BRAKE_FRICTION
    /** From 63 in/s these two give 43 in/s after 0.1 s, 28 after 0.2 s, 7 after 0.4 s (measured: 44, 27, 6). */
    public static double FORWARD_BRAKE_DRAG = 2.69;
    public static double FORWARD_BRAKE_FRICTION = 57;
    public static double STRAFE_BRAKE_DRAG = 4.83;
    public static double STRAFE_BRAKE_FRICTION = 25;

    // ---- Turning: turn acceleration = TURN_PUSH * command - TURN_DRAG * turn rate (rad/s) --------------------
    /** Only used to turn the velocity and the field-centric command while looking ahead. The turret's own lead
     *  for turning (TurretCalc) still uses the measured turn rate: the model was no better at that. */
    public static double TURN_PUSH = 57;
    public static double TURN_DRAG = 7.3;

    /** The sticks count as released when forward + strafe + turn command (each 0..1) add up to less than this. */
    public static double RELEASED_BELOW = 0.03;

    // ---- Steady driving (Robot's feed gate: "any speed if steady") ---------------------------------------------
    /** The driving counts as steady while the measured velocity is within this of its own average over about the
     *  last 0.1 s, in/s (5 = speeding up or slowing down by less than about 50 in/s^2), and ...
     *  In the 2026-11-29 log (all short hops, never a steady pass) 5 was never held for 0.3 s above 35 in/s. If
     *  a real steady pass never counts as steady, the velocity is noisier than this: raise it. */
    public static double STEADY_MAX_SPEED_CHANGE_IN_S = 5;
    /** ... the drive command is within this of its own average over the same time (fraction of full power). So
     *  letting go of the sticks, or flipping them, ends "steady" on that loop, before the robot has slowed. */
    public static double STEADY_MAX_COMMAND_CHANGE = 0.1;

    // ---- Robot not responding to the sticks (against a wall, pinned by another robot) --------------------------
    /** The sticks are ignored (predict() hands back the measured velocity) while the model expects at least
     *  NOT_RESPONDING_MIN_ACCEL of acceleration, in/s^2, but the robot shows less than NOT_RESPONDING_FRACTION
     *  of it, for NOT_RESPONDING_SEC. Without this, holding the stick into a wall made the aim lead for a
     *  speed-up that never came (up to 7 in off at the HIVE at full stick, 2026-11-29). It ends on the first
     *  loop the robot responds again or the sticks are released. */
    public static double NOT_RESPONDING_MIN_ACCEL = 80;
    public static double NOT_RESPONDING_FRACTION = 0.3;
    public static double NOT_RESPONDING_SEC = 0.2;
    /** Only below this measured speed, in/s: a robot against a wall or pinned is slow. Without this, a robot
     *  near its top speed on a tired battery (it can't speed up as the model expects) counted as not responding
     *  (driveLog_20261129_064326: once, at 55 in/s), and the sticks stayed ignored into the start of a reversal. */
    public static double NOT_RESPONDING_MAX_SPEED_IN_S = 15;

    // ---- Braking or reversing (TurretCalc uses its faster acceleration limit then) -------------------------------
    /** The robot counts as braking / reversing while it is faster than this, in/s, with the sticks released or
     *  pushed against the way it is moving ... */
    public static double BRAKING_MIN_SPEED_IN_S = 8;
    /** ... and for this long afterwards, seconds, so it covers the stop and the start of the drive out. */
    public static double BRAKING_HOLD_SEC = 0.3;

    /** Friction fades out below about this speed, in/s, so the model settles at zero and doesn't flip sign. */
    private static final double FRICTION_FADE_IN_S = 3.0;
    /** The -look-ahead is worked out in steps of about this long, seconds. */
    private static final double STEP_SEC = 0.01;
    /** Longest look-ahead allowed, seconds. */
    private static final double MAX_LEAD_SEC = 0.5;
    /** Time constant of the slow averages "steady" is measured against, seconds. */
    private static final double STEADY_FILTER_SEC = 0.1;
    /** The model's expected acceleration is read over this long, seconds. */
    private static final double RESPONSE_LOOK_SEC = 0.05;

    // This loop's drive command: robot frame, fraction of full power (forward +, left +, counter-clockwise +).
    private boolean hasCommand = false;
    private double forward, left, turn;
    private boolean fieldCentric;

    // Outputs of predict().
    private double outVx, outVy, outDx, outDy, outDHeading;

    // Steady driving: slow averages of the velocity and of the command (in the driver's frame), how far the
    // current values are from them, and how long both have been inside the limits.
    private boolean steadyReady = false;
    private double slowVx, slowVy, slowA, slowB, slowTurn;
    private double speedChange, commandChange, steadySec;
    // Not responding: how long the robot has shown too little of the acceleration the model expects.
    private double stuckSec;
    private boolean notResponding = false;
    // Braking / reversing: time since it was last true.
    private double sinceBrakingSec = 1e9;

    /** TeleOp, every loop after the drivetrain has driven: the command it sent (Drivetrain.commandForward() /
     *  commandLeft() / commandTurn()), and whether it is driving field-centric. */
    public void setCommand(double forward, double left, double turn, boolean fieldCentric) {
        this.forward = forward;
        this.left = left;
        this.turn = turn;
        this.fieldCentric = fieldCentric;
        hasCommand = true;
    }

    /** End of the loop: the command is used once. If TeleOp stops sending it (or it's an auto), predict() hands
     *  back the measured velocity. */
    public void clearCommand() {
        hasCommand = false;
    }

    /** True in the TeleOp loop (between setCommand() and clearCommand()). */
    public boolean hasCommand() { return hasCommand; }

    /**
     * Looks ahead by leadSec. Read the result with vx() / vy() / speed() / dx() / dy() / dHeading().
     *
     * @param heading robot heading now, radians
     * @param vx      measured field velocity now, in/s
     * @param vy      measured field velocity now, in/s
     * @param omega   measured turn rate now, rad/s (CCW +)
     * @param leadSec how far ahead, seconds (0 or less, or no command this loop: the result is "no change")
     */
    public void predict(double heading, double vx, double vy, double omega, double leadSec) {
        if (notResponding) leadSec = 0.0;   // against a wall / pinned: the sticks say nothing about what comes next
        simulate(heading, vx, vy, omega, leadSec);
    }

    private void simulate(double heading, double vx, double vy, double omega, double leadSec) {
        if (!begin(heading, vx, vy, omega, 1.0) || !(leadSec > 0.0)) return;
        if (leadSec > MAX_LEAD_SEC) leadSec = MAX_LEAD_SEC;
        advance(leadSec);
        finish(heading);
    }

    /**
     * Pre-aim: looks ahead to where the robot will be when it can shoot, instead of one lead from now. Read the
     * result like predict()'s.
     *
     * Runs the model on until the speed has dropped to slowTo: as if the sticks changed to brakeStick times what
     * they are now (0 = let go, -1 = pushed the other way) at this moment, or with the sticks as they are if
     * that slows the robot sooner (the driver is already braking harder than that). The feed gate opens gateLookSec
     * before that point (it looks that far ahead itself), and the result is the robot leadSec after the gate
     * opens. Already slow enough: exactly predict(leadSec).
     *
     * @return seconds until the gate's speed check would pass (0 = it passes now)
     */
    public double predictForShot(double heading, double vx, double vy, double omega, double leadSec,
                                 double slowTo, double gateLookSec, double brakeStick) {
        if (notResponding || !hasCommand || !(leadSec > 0.0)) {
            predict(heading, vx, vy, omega, leadSec);
            return 0.0;
        }
        if (leadSec > MAX_LEAD_SEC) leadSec = MAX_LEAD_SEC;
        // Whichever slows the robot sooner: the sticks as they are, or the assumed brake. (Sticks only eased off,
        // or on their way through the middle of a flip, slow it later than the brake would: the brake is still
        // what to aim for, or the aim would jump for the loop or two the sticks take to get there.)
        double asIs = slowAfter(heading, vx, vy, omega, 1.0, slowTo);
        if (Double.isNaN(asIs)) return 0.0; // nothing to work from: begin() left the measured velocity in place
        double wait = asIs;
        if (asIs != 0.0) {
            double braked = slowAfter(heading, vx, vy, omega, brakeStick, slowTo);
            if (braked >= 0 && (asIs < 0 || braked < asIs)) wait = braked;  // the state is the braked one already
            else if (asIs >= 0) wait = slowAfter(heading, vx, vy, omega, 1.0, slowTo); // back to the sticks as they are
            else wait = MAX_LEAD_SEC; // neither gets there in that long: aim for where the brake has got to
        }
        double open = Math.max(0.0, wait - Math.max(0.0, gateLookSec));
        advance(open + leadSec - wait);
        finish(heading);
        return open;
    }

    /** Runs a look-ahead (sticks times stick) until the speed is slowTo or less. Returns how long that took,
     *  -1 if it didn't within MAX_LEAD_SEC, NaN if there is nothing to work from. The state stays where it stopped. */
    private double slowAfter(double heading, double vx, double vy, double omega, double stick, double slowTo) {
        if (!begin(heading, vx, vy, omega, stick)) return Double.NaN;
        double t = 0.0;
        while (Math.hypot(simF, simL) > slowTo) {
            if (t >= MAX_LEAD_SEC - 1e-9) return -1.0;
            step(STEP_SEC);
            t += STEP_SEC;
        }
        return t;
    }

    // A look-ahead in progress: robot-frame velocity (forward +, left +), turn rate, heading, distance moved on
    // the field, and the command it holds (in field directions when driving field-centric).
    private double simF, simL, simW, simH, simDx, simDy, simHoldA, simHoldB, simTurn;
    private boolean simReleased;

    /** Starts a look-ahead from the measured state with the sticks at stick times what they are (1 = as they
     *  are). False (and the outputs say "no change") if there is no command this loop or the inputs are bad. */
    private boolean begin(double heading, double vx, double vy, double omega, double stick) {
        outVx = vx;
        outVy = vy;
        outDx = 0.0;
        outDy = 0.0;
        outDHeading = 0.0;
        if (!hasCommand) return false;
        if (Double.isNaN(heading) || Double.isNaN(vx) || Double.isNaN(vy) || Double.isInfinite(vx)
                || Double.isInfinite(vy)) return false;
        if (Double.isNaN(omega) || Double.isInfinite(omega)) omega = 0.0;

        double cos = Math.cos(heading), sin = Math.sin(heading);
        simF = vx * cos + vy * sin;
        simL = -vx * sin + vy * cos;
        simW = omega;
        simH = heading;
        simDx = 0.0;
        simDy = 0.0;

        double cmdForward = forward * stick, cmdLeft = left * stick;
        simTurn = stick > 0 ? turn * stick : 0.0; // a brake assumed for the driver doesn't keep turning
        simHoldA = cmdForward;
        simHoldB = cmdLeft;
        if (fieldCentric) {
            simHoldA = cmdForward * cos - cmdLeft * sin;
            simHoldB = cmdForward * sin + cmdLeft * cos;
        }
        simReleased = Math.abs(cmdForward) + Math.abs(cmdLeft) + Math.abs(simTurn) < RELEASED_BELOW;
        return true;
    }

    /** Moves the look-ahead on by sec (in steps of STEP_SEC or less). */
    private void advance(double sec) {
        if (!(sec > 0.0)) return;
        int steps = Math.max(1, (int) Math.ceil(sec / STEP_SEC - 1e-9));
        double dt = sec / steps;
        for (int i = 0; i < steps; i++) step(dt);
    }

    private void step(double dt) {
        double cos = Math.cos(simH), sin = Math.sin(simH);
        double af, al, aw;
        if (simReleased) {
            af = -FORWARD_BRAKE_DRAG * simF - FORWARD_BRAKE_FRICTION * Math.tanh(simF / FRICTION_FADE_IN_S);
            al = -STRAFE_BRAKE_DRAG * simL - STRAFE_BRAKE_FRICTION * Math.tanh(simL / FRICTION_FADE_IN_S);
            aw = -TURN_DRAG * simW;
        } else {
            double cf = simHoldA, cl = simHoldB;
            if (fieldCentric) {
                cf = simHoldA * cos + simHoldB * sin;
                cl = -simHoldA * sin + simHoldB * cos;
            }
            double ct = simTurn;
            // The drivetrain scales the wheel powers so none is over 1.
            double scale = Math.max(1.0, Math.abs(cf) + Math.abs(cl) + Math.abs(ct));
            cf /= scale;
            cl /= scale;
            ct /= scale;
            af = FORWARD_PUSH * cf - FORWARD_DRAG * simF - FORWARD_FRICTION * Math.tanh(simF / FRICTION_FADE_IN_S);
            al = STRAFE_PUSH * cl - STRAFE_DRAG * simL - STRAFE_FRICTION * Math.tanh(simL / FRICTION_FADE_IN_S);
            aw = TURN_PUSH * ct - TURN_DRAG * simW;
        }
        // The robot frame turns with the robot: a velocity that is steady on the field swings round in it.
        af += simW * simL;
        al -= simW * simF;

        simF += af * dt;
        simL += al * dt;
        simW += aw * dt;
        simH += simW * dt;
        cos = Math.cos(simH);
        sin = Math.sin(simH);
        simDx += (simF * cos - simL * sin) * dt;
        simDy += (simF * sin + simL * cos) * dt;
    }

    /** Hands the look-ahead's state to vx() / vy() / dx() / dy() / dHeading(). */
    private void finish(double heading) {
        double cos = Math.cos(simH), sin = Math.sin(simH);
        outVx = simF * cos - simL * sin;
        outVy = simF * sin + simL * cos;
        outDx = simDx;
        outDy = simDy;
        outDHeading = simH - heading;
    }

    /**
     * Every loop, after setCommand() and before predict(): updates how long the driving has been steady, whether
     * the robot is responding to the sticks, and whether it is braking / reversing. dtSec = time since the last
     * call. With no command this loop (autos) none of them is ever true.
     */
    public void track(double dtSec, double heading, double vx, double vy, double omega) {
        if (!hasCommand || Double.isNaN(heading) || Double.isNaN(vx) || Double.isNaN(vy)) {
            steadyReady = false;
            speedChange = 0.0;
            commandChange = 0.0;
            steadySec = 0.0;
            stuckSec = 0.0;
            notResponding = false;
            sinceBrakingSec = 1e9;
            return;
        }
        // The command in the driver's frame, so a held stick stays "the same" while the robot turns.
        double a = forward, b = left;
        if (fieldCentric) {
            a = forward * Math.cos(heading) - left * Math.sin(heading);
            b = forward * Math.sin(heading) + left * Math.cos(heading);
        }
        if (!steadyReady) {
            slowVx = vx;
            slowVy = vy;
            slowA = a;
            slowB = b;
            slowTurn = turn;
            steadyReady = true;
            steadySec = 0.0;
        }
        if (!(dtSec > 0.0)) dtSec = 0.0;
        if (dtSec > 0.1) dtSec = 0.1;
        speedChange = Math.hypot(vx - slowVx, vy - slowVy);
        commandChange = Math.sqrt((a - slowA) * (a - slowA) + (b - slowB) * (b - slowB)
                + (turn - slowTurn) * (turn - slowTurn));
        if (steady(1.0)) steadySec += dtSec;
        else steadySec = 0.0;

        boolean released = Math.abs(forward) + Math.abs(left) + Math.abs(turn) < RELEASED_BELOW;

        // Responding? The acceleration the model expects now, against the one the robot has shown over about the
        // last 0.1 s (velocity minus its slow average), measured along the direction the model expects.
        simulate(heading, vx, vy, omega, RESPONSE_LOOK_SEC);
        double expectX = (outVx - vx) / RESPONSE_LOOK_SEC, expectY = (outVy - vy) / RESPONSE_LOOK_SEC;
        double expect = Math.hypot(expectX, expectY);
        boolean stuckNow = false;
        if (!released && expect >= NOT_RESPONDING_MIN_ACCEL
                && Math.hypot(vx, vy) < NOT_RESPONDING_MAX_SPEED_IN_S) {
            double shownX = (vx - slowVx) / STEADY_FILTER_SEC, shownY = (vy - slowVy) / STEADY_FILTER_SEC;
            double fraction = (shownX * expectX + shownY * expectY) / (expect * expect);
            stuckNow = fraction < NOT_RESPONDING_FRACTION;
        }
        stuckSec = stuckNow ? stuckSec + dtSec : 0.0;
        notResponding = stuckSec >= NOT_RESPONDING_SEC;

        // Braking / reversing: moving, with the sticks released or pushed against the motion.
        double cosH = Math.cos(heading), sinH = Math.sin(heading);
        double f = vx * cosH + vy * sinH, l = -vx * sinH + vy * cosH;
        boolean against = Math.abs(forward) + Math.abs(left) >= 0.1 && forward * f + left * l < 0.0;
        boolean brakingNow = Math.hypot(vx, vy) >= BRAKING_MIN_SPEED_IN_S && (released || against);
        sinceBrakingSec = brakingNow ? 0.0 : Math.min(1e9, sinceBrakingSec + dtSec);

        double alpha = 1.0 - Math.exp(-dtSec / STEADY_FILTER_SEC);
        slowVx += alpha * (vx - slowVx);
        slowVy += alpha * (vy - slowVy);
        slowA += alpha * (a - slowA);
        slowB += alpha * (b - slowB);
        slowTurn += alpha * (turn - slowTurn);
    }

    /** True while the velocity and the command are inside the steady limits times slack (1 = the limits). */
    public boolean steady(double slack) {
        return steadyReady && speedChange <= STEADY_MAX_SPEED_CHANGE_IN_S * slack
                && commandChange <= STEADY_MAX_COMMAND_CHANGE * slack;
    }
    /** True while the robot isn't responding to the sticks (wall, pin): predict() then ignores them. */
    public boolean notResponding() { return notResponding; }
    /** True while the robot is braking or reversing, and for BRAKING_HOLD_SEC after. */
    public boolean braking() { return sinceBrakingSec <= BRAKING_HOLD_SEC; }
    /** How long the driving has been steady without a break, seconds. 0 = not steady. */
    public double steadySec() { return steadySec; }
    /** How far the velocity is from its recent average, in/s (telemetry / logs). */
    public double speedChange() { return speedChange; }

    /** Field velocity after the look-ahead, in/s. */
    public double vx() { return outVx; }
    public double vy() { return outVy; }
    /** Speed after the look-ahead, in/s. */
    public double speed() { return Math.hypot(outVx, outVy); }
    /** How far the robot moves over the look-ahead, field inches. */
    public double dx() { return outDx; }
    public double dy() { return outDy; }
    /** How far the robot turns over the look-ahead, radians (CCW +). */
    public double dHeading() { return outDHeading; }
}
