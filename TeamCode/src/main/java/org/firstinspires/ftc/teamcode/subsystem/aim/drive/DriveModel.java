package org.firstinspires.ftc.teamcode.subsystem.aim.drive;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public final class DriveModel {
    public static double FORWARD_PUSH = 257;
    // 2.49 since 2026-12-20 (was 2.35): full forward power now levels off at 90.8 in/s, the forward top speed
    // Pedro's tuner measured (maxAchievableForwardVelocity in pedro/Constants.java). 2.35 levelled off at 96.2.
    // The 29 Nov drive logs fit 2.49 better too: 2.35 ran 2 to 4 in/s fast over their full-power stretches.
    public static double FORWARD_DRAG = 2.49;
    public static double FORWARD_FRICTION = 31;
    public static double STRAFE_PUSH = 222;
    // 2.71 since 2026-12-20 (was 3.27): full sideways power now levels off at 76.4 in/s, the strafe top speed
    // Pedro's tuner measured (maxAchievableStrafeVelocity in pedro/Constants.java). 3.27 levelled off at 63.
    public static double STRAFE_DRAG = 2.71;
    public static double STRAFE_FRICTION = 15;

    public static double FORWARD_BRAKE_DRAG = 2.69;
    public static double FORWARD_BRAKE_FRICTION = 57;
    public static double STRAFE_BRAKE_DRAG = 4.83;
    public static double STRAFE_BRAKE_FRICTION = 25;

    public static double TURN_PUSH = 57;
    // 6.13 since 2026-12-20 (was 7.3): full turn power now levels off at 9.30 rad/s = 533 deg/s, the robot's
    // measured top turn rate. 7.3 levelled off at 447 deg/s.
    public static double TURN_DRAG = 6.13;
    // How a turn dies away once the turn stick is let go, fitted to the 29 Nov drive logs on 2026-12-21.
    // All sticks let go: about 40 % of the turn rate is left after 0.05 s, 15 % after 0.1 s and none after
    // 0.15 s (10 cases, from 100 to 210 deg/s). Turn stick let go with a drive stick still held: about 40 %
    // after 0.1 s (35 cases). TURN_DRAG alone, the model for both until then, leaves 54 % after 0.1 s, so the
    // turret was led for a turn that had already stopped. Pedro's headingBrakeCoefficients say 24 % after 0.1 s.
    // As before: TURN_BRAKE_DRAG = TURN_COAST_DRAG = TURN_DRAG and TURN_BRAKE_FRICTION = 0.
    public static double TURN_BRAKE_DRAG = 12;
    public static double TURN_BRAKE_FRICTION = 14;
    public static double TURN_COAST_DRAG = 9.2;

    public static double RELEASED_BELOW = 0.03;

    public static double STEADY_MAX_SPEED_CHANGE_IN_S = 5;
    public static double STEADY_MAX_COMMAND_CHANGE = 0.1;

    public static double NOT_RESPONDING_MIN_ACCEL = 80;
    public static double NOT_RESPONDING_FRACTION = 0.3;
    public static double NOT_RESPONDING_SEC = 0.2;
    public static double NOT_RESPONDING_MAX_SPEED_IN_S = 15;

    public static double BRAKING_MIN_SPEED_IN_S = 8;
    public static double BRAKING_HOLD_SEC = 0.3;

    private static final double FRICTION_FADE_IN_S = 3.0;
    private static final double TURN_FRICTION_FADE_RAD_S = 1.5;
    private static final double STEP_SEC = 0.01;
    private static final double MAX_LEAD_SEC = 0.5;
    private static final double STEADY_FILTER_SEC = 0.1;
    private static final double RESPONSE_LOOK_SEC = 0.05;

    private boolean hasCommand = false;
    private double forward, left, turn;
    private boolean fieldCentric;

    private double outVx, outVy, outDx, outDy, outDHeading;

    private boolean steadyReady = false;
    private double slowVx, slowVy, slowA, slowB, slowTurn;
    private double speedChange, commandChange, steadySec;
    private double stuckSec;
    private boolean notResponding = false;
    private double sinceBrakingSec = 1e9;

    public void setCommand(double forward, double left, double turn, boolean fieldCentric) {
        this.forward = forward;
        this.left = left;
        this.turn = turn;
        this.fieldCentric = fieldCentric;
        hasCommand = true;
    }

    public void clearCommand() {
        hasCommand = false;
    }

    public boolean hasCommand() { return hasCommand; }

    public void predict(double heading, double vx, double vy, double omega, double leadSec) {
        if (notResponding) leadSec = 0.0;
        simulate(heading, vx, vy, omega, leadSec);
    }

    private void simulate(double heading, double vx, double vy, double omega, double leadSec) {
        if (!begin(heading, vx, vy, omega, 1.0) || !(leadSec > 0.0)) return;
        if (leadSec > MAX_LEAD_SEC) leadSec = MAX_LEAD_SEC;
        advance(leadSec);
        finish(heading);
    }

    public double predictForShot(double heading, double vx, double vy, double omega, double leadSec,
                                 double slowTo, double gateLookSec, double brakeStick) {
        if (notResponding || !hasCommand || !(leadSec > 0.0)) {
            predict(heading, vx, vy, omega, leadSec);
            return 0.0;
        }
        if (leadSec > MAX_LEAD_SEC) leadSec = MAX_LEAD_SEC;
        double asIs = slowAfter(heading, vx, vy, omega, 1.0, slowTo);
        if (Double.isNaN(asIs)) return 0.0;
        double wait = asIs;
        if (asIs != 0.0) {
            double braked = slowAfter(heading, vx, vy, omega, brakeStick, slowTo);
            if (braked >= 0 && (asIs < 0 || braked < asIs)) wait = braked;
            else if (asIs >= 0) wait = slowAfter(heading, vx, vy, omega, 1.0, slowTo);
            else wait = MAX_LEAD_SEC;
        }
        double open = Math.max(0.0, wait - Math.max(0.0, gateLookSec));
        advance(open + leadSec - wait);
        finish(heading);
        return open;
    }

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

    private double simF, simL, simW, simH, simDx, simDy, simHoldA, simHoldB, simTurn;
    private boolean simReleased;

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
        simTurn = stick > 0 ? turn * stick : 0.0;
        simHoldA = cmdForward;
        simHoldB = cmdLeft;
        if (fieldCentric) {
            simHoldA = cmdForward * cos - cmdLeft * sin;
            simHoldB = cmdForward * sin + cmdLeft * cos;
        }
        simReleased = Math.abs(cmdForward) + Math.abs(cmdLeft) + Math.abs(simTurn) < RELEASED_BELOW;
        return true;
    }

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
            aw = -TURN_BRAKE_DRAG * simW - TURN_BRAKE_FRICTION * Math.tanh(simW / TURN_FRICTION_FADE_RAD_S);
        } else {
            double cf = simHoldA, cl = simHoldB;
            if (fieldCentric) {
                cf = simHoldA * cos + simHoldB * sin;
                cl = -simHoldA * sin + simHoldB * cos;
            }
            double ct = simTurn;
            double scale = Math.max(1.0, Math.abs(cf) + Math.abs(cl) + Math.abs(ct));
            cf /= scale;
            cl /= scale;
            ct /= scale;
            af = FORWARD_PUSH * cf - FORWARD_DRAG * simF - FORWARD_FRICTION * Math.tanh(simF / FRICTION_FADE_IN_S);
            al = STRAFE_PUSH * cl - STRAFE_DRAG * simL - STRAFE_FRICTION * Math.tanh(simL / FRICTION_FADE_IN_S);
            aw = TURN_PUSH * ct - (Math.abs(simTurn) < RELEASED_BELOW ? TURN_COAST_DRAG : TURN_DRAG) * simW;
        }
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

    private void finish(double heading) {
        double cos = Math.cos(simH), sin = Math.sin(simH);
        outVx = simF * cos - simL * sin;
        outVy = simF * sin + simL * cos;
        outDx = simDx;
        outDy = simDy;
        outDHeading = simH - heading;
    }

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

    public boolean steady(double slack) {
        return steadyReady && speedChange <= STEADY_MAX_SPEED_CHANGE_IN_S * slack
                && commandChange <= STEADY_MAX_COMMAND_CHANGE * slack;
    }
    public boolean notResponding() { return notResponding; }
    public boolean braking() { return sinceBrakingSec <= BRAKING_HOLD_SEC; }
    public double steadySec() { return steadySec; }
    public double speedChange() { return speedChange; }

    public double vx() { return outVx; }
    public double vy() { return outVy; }
    public double speed() { return Math.hypot(outVx, outVy); }
    public double dx() { return outDx; }
    public double dy() { return outDy; }
    public double dHeading() { return outDHeading; }
}
