package org.firstinspires.ftc.teamcode.pedro.procedures.BIOBUZZ_Pedro_Auto_Base.auto;


/** Pure Java autonomous sequence. Times are monotonic milliseconds since START. */
public final class AutoLogic {
    public enum State { PRE_SHOOT, PATH1, WAIT1, PATH2, PATH3, SHOOT3A, LOWER3,
        FORWARD3, WAIT3, RETURN3, SHOOT3B, PATH4, LOWER4, FORWARD4, WAIT4,
        RETURN4, PATH5, WAIT5_RAISE, SHOOT5, PATH6, DONE }

    public interface IO {
        void startPath(int number);
        boolean pathFinished();
        void driveForward(double power);
        void stopDrive();
        void setIntake(boolean on);
        void setShooter(boolean on);
        void startLift(boolean up);
        boolean liftFinished();
        void stopAll();
    }

    public static final long MATCH_MS = 30000, SHOT_MS = 1400, PATH1_WAIT_MS = 700;
    public static final long FORWARD_MS = 100, WAIT3_MS = 1300, WAIT4_MS = 1200;
    public static final long PATH5_LIFT_MS = 700, MIN_RESERVE_MS = 8000, MARGIN_MS = 2000;
    // Placeholder estimates MUST be measured on this robot. Used for budget decisions only.
    public static final long[] PATH_EST_MS = {0, 3000, 4000, 3000, 4000, 4000, 2000};

    private final IO io;
    private State state;
    private long entered, path5Start, returnDuration = FORWARD_MS;
    private boolean emergency, raised5, liftDownRequested;
    private int nextPath = 1;

    public AutoLogic(IO io) { this.io = io; }
    public State state() { return state; }
    public boolean emergency() { return emergency; }
    public long remaining(long now) { return Math.max(0, MATCH_MS - now); }
    public long threshold() {
        long estimate = MARGIN_MS;
        for (int p = nextPath; p <= 6; p++) estimate += PATH_EST_MS[p];
        return Math.max(MIN_RESERVE_MS, estimate);
    }
    public void start(long now) { transition(State.PRE_SHOOT, now); }
    private boolean expired(long now, long ms) { return now - entered >= ms; }
    private void transition(State s, long now) {
        state = s; entered = now;
        switch (s) {
            case PRE_SHOOT: case SHOOT3A: case SHOOT3B: case SHOOT5:
                io.setIntake(true); io.setShooter(true); break;
            case PATH1: case PATH2: case PATH3: case PATH4: case PATH5: case PATH6:
                int p = (s == State.PATH1) ? 1 : (s == State.PATH2) ? 2 :
                        (s == State.PATH3) ? 3 : (s == State.PATH4) ? 4 :
                        (s == State.PATH5) ? 5 : 6;
                nextPath = p;
                if (p == 2) io.setIntake(false);
                if (p == 5) { path5Start = now; raised5 = !liftDownRequested; }
                io.startPath(p); break;
            case LOWER3: case LOWER4:
                io.setShooter(false); io.setIntake(true); liftDownRequested=true; io.startLift(false); break;
            case FORWARD3: case FORWARD4: io.driveForward(1.0); break;
            case WAIT3: case WAIT4: io.stopDrive(); break;
            case RETURN3: case RETURN4: io.driveForward(-1.0); break;
            case DONE: io.stopAll(); break;
            default: break;
        }
    }
    private void stopShot() { io.setShooter(false); io.setIntake(false); }
    private void raise5(long now) {
        if (!raised5 && now - path5Start >= PATH5_LIFT_MS) {
            raised5 = true; liftDownRequested=false; io.startLift(true); io.setIntake(false);
        }
    }
    private void leaveCollection(int path, long now) {
        io.stopDrive();
        if (path == 3) {
            liftDownRequested=false;
            if (emergency) { io.setIntake(false); io.startLift(true); transition(State.PATH4, now); }
            else { io.startLift(true); transition(State.SHOOT3B, now); }
        } else transition(State.PATH5, now);
    }
    public void update(long now) {
        if (state == null || state == State.DONE) return;
        if (now >= MATCH_MS) { transition(State.DONE, now); return; }
        if (remaining(now) <= threshold()) emergency = true;
        switch (state) {
            case PRE_SHOOT:
                if (emergency || expired(now, SHOT_MS)) { io.setShooter(false); transition(State.PATH1, now); }
                break;
            case PATH1:
                if (io.pathFinished()) { nextPath = 2; transition(State.WAIT1, now); }
                break;
            case WAIT1:
                if (emergency || expired(now, PATH1_WAIT_MS)) transition(State.PATH2, now);
                break;
            case PATH2:
                if (io.pathFinished()) transition(State.PATH3, now);
                break;
            case PATH3:
                if (io.pathFinished()) { nextPath = 4; transition(emergency ? State.PATH4 : State.SHOOT3A, now); }
                break;
            case SHOOT3A:
                if (emergency) { stopShot(); transition(State.PATH4, now); }
                else if (expired(now, SHOT_MS)) transition(State.LOWER3, now);
                break;
            case LOWER3:
                if (emergency) { liftDownRequested=false; io.setIntake(false); io.startLift(true); transition(State.PATH4, now); }
                else if (io.liftFinished()) transition(State.FORWARD3, now);
                break;
            case FORWARD3: case FORWARD4:
                if (emergency || expired(now, FORWARD_MS)) {
                    boolean p3 = state == State.FORWARD3;
                    returnDuration = Math.min(FORWARD_MS, Math.max(0, now - entered));
                    transition(emergency ? (p3 ? State.RETURN3 : State.RETURN4) : (p3 ? State.WAIT3 : State.WAIT4), now);
                } break;
            case WAIT3: case WAIT4:
                if (emergency || expired(now, state == State.WAIT3 ? WAIT3_MS : WAIT4_MS)) {
                    boolean p3 = state == State.WAIT3;
                    returnDuration = FORWARD_MS;
                    transition(p3 ? State.RETURN3 : State.RETURN4, now);
                } break;
            case RETURN3: case RETURN4:
                if (expired(now, returnDuration)) leaveCollection(state == State.RETURN3 ? 3 : 4, now);
                break;
            case SHOOT3B:
                if (emergency || expired(now, SHOT_MS)) { stopShot(); transition(State.PATH4, now); }
                break;
            case PATH4:
                if (io.pathFinished()) { nextPath = 5; transition(emergency ? State.PATH5 : State.LOWER4, now); }
                break;
            case LOWER4:
                if (emergency) { liftDownRequested=false; io.startLift(true); io.setIntake(false); transition(State.PATH5, now); }
                else if (io.liftFinished()) transition(State.FORWARD4, now);
                break;
            case PATH5:
                raise5(now);
                if (io.pathFinished()) {
                    nextPath = 6;
                    if (!raised5) transition(State.WAIT5_RAISE, now);
                    else transition(emergency ? State.PATH6 : State.SHOOT5, now);
                } break;
            case WAIT5_RAISE:
                raise5(now);
                if (raised5) transition(emergency ? State.PATH6 : State.SHOOT5, now);
                break;
            case SHOOT5:
                if (emergency || expired(now, SHOT_MS)) { stopShot(); transition(State.PATH6, now); }
                break;
            case PATH6:
                if (io.pathFinished()) transition(State.DONE, now);
                break;
            default: break;
        }
    }
}
