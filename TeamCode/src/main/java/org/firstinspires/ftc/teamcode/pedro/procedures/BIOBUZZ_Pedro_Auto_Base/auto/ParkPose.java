package org.firstinspires.ftc.teamcode.pedro.procedures.BIOBUZZ_Pedro_Auto_Base.auto;

import java.io.*;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/** One-use field pose on the Robot Controller. No alliance is stored. */
public final class ParkPose {
    public final double xIn, yIn, headingDeg;
    public final long capturedMs;
    private static final int FORMAT=0x425A0001;
    private static final long MAX_AGE_MS=120000L;
    ParkPose(double x,double y,double h,long ms) {
        xIn=x; yIn=y; headingDeg=h; capturedMs=ms;
    }
    boolean valid() {
        return Double.isFinite(xIn) && Double.isFinite(yIn) && Double.isFinite(headingDeg)
            && Math.abs(headingDeg)<=180.001 && capturedMs>0;
    }
    private static File file() {
        return AppUtil.getInstance().getSettingsFile("biobuzz-park-v1.bin");
    }
    static synchronized void clear() {
        File f=file();
        if (f.exists() && !f.delete()) throw new IllegalStateException("Cannot invalidate old park pose");
    }
    synchronized static void save(ParkPose p) throws IOException {
        if (!p.valid()) throw new IOException("Invalid field pose");
        File f=file(), tmp=new File(f.getPath()+".tmp");
        File parent=f.getParentFile();
        if (parent!=null && !parent.isDirectory() && !parent.mkdirs() && !parent.isDirectory()) {
            throw new IOException("Cannot create FTC settings directory");
        }
        try (FileOutputStream stream=new FileOutputStream(tmp);
             DataOutputStream out=new DataOutputStream(stream)) {
            out.writeInt(FORMAT); out.writeLong(p.capturedMs);
            out.writeDouble(p.xIn); out.writeDouble(p.yIn); out.writeDouble(p.headingDeg);
            out.flush(); stream.getFD().sync();
        }
        if (!tmp.renameTo(f)) throw new IOException("Cannot commit park pose");
    }
    /** Call once at TeleOp start. Fail closed on stale, missing or invalid data. */
    public static synchronized ParkPose consume() {
        try {
            File f=file();
            if (!f.isFile()) return null;
            ParkPose p;
            try (DataInputStream in=new DataInputStream(new FileInputStream(f))) {
                if (in.readInt()!=FORMAT) return null;
                long ms=in.readLong();
                p=new ParkPose(in.readDouble(),in.readDouble(),in.readDouble(),ms);
                if (in.read()!=-1) return null;
            } finally { clear(); }
            long now=System.currentTimeMillis();
            return p.valid() && p.capturedMs<=now && now-p.capturedMs<=MAX_AGE_MS ? p : null;
        } catch (IOException | RuntimeException failure) { return null; }
    }
    public enum Axis { X, Y }
    /** Axis is the coordinate that changes across the mirror line. */
    public Boolean redFor(Axis axis,double centerIn,boolean redOnHighSide,double deadbandIn) {
        if (!valid() || axis==null || !Double.isFinite(centerIn) ||
                !Double.isFinite(deadbandIn) || deadbandIn<0) return null;
        double delta=(axis==Axis.X ? xIn : yIn)-centerIn;
        if (!Double.isFinite(delta) || Math.abs(delta)<=deadbandIn) return null;
        return (delta>0)==redOnHighSide;
    }
}
