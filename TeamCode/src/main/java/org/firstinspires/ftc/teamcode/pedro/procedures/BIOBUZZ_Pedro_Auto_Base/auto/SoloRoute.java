package org.firstinspires.ftc.teamcode.pedro.procedures.BIOBUZZ_Pedro_Auto_Base.auto;

/** SoloRoute geometry copied from Experimental1.pp.json. X/Y are assumed inches. */
public final class SoloRoute {
    public static final class Point {
        public final double x, y;
        public Point(double x, double y) { this.x=x; this.y=y; }
    }
    public static final class Path {
        public final Point[] points;
        public final double startDeg, endDeg;
        public final boolean reverse;
        public Path(double startDeg, double endDeg, boolean reverse, Point... points) {
            this.startDeg=startDeg; this.endDeg=endDeg; this.reverse=reverse; this.points=points;
        }
        public Point at(double t) {
            t=Math.max(0,Math.min(1,t));
            double[] x=new double[points.length], y=new double[points.length];
            for (int i=0;i<points.length;i++) { x[i]=points[i].x; y[i]=points[i].y; }
            for (int n=points.length-1;n>0;n--) for (int i=0;i<n;i++) {
                x[i]=x[i]*(1-t)+x[i+1]*t; y[i]=y[i]*(1-t)+y[i+1]*t;
            }
            return new Point(x[0],y[0]);
        }
        /** Legacy .pp line-level linear headings use the short turn; reverse is retained as raw data only. */
        public double headingRad(double t) {
            double delta=((endDeg-startDeg+540)%360)-180;
            return Math.toRadians(startDeg+delta*Math.max(0,Math.min(1,t)));
        }
    }
    public static final Point START = new Point(57.5088553313393,9.546833854704989);
    public static final double START_HEADING_RAD = Math.toRadians(90);
    private static Point p(double x,double y) { return new Point(x,y); }
    public static final Path[] PATHS = new Path[] { null,
        new Path(180,180,true, START, p(9.47832147276307,9.232444834813316)),
        new Path(180,90,true, p(9.47832147276307,9.232444834813316),
            p(25.258277148685906,1.843012811134633),p(36.88214592040196,103.85362345372266)),
        new Path(90,90,false, p(36.88214592040196,103.85362345372266),
            p(44.93185128658667,121.6280789827628),p(46.32190549685757,113.46899114028668),
            p(46.53413058178625,125.39762528356545)),
        new Path(90,-180,false,p(46.53413058178625,125.39762528356545),
            p(29.507783977001907,115.78483826566206),p(19.471768757290782,52.28358936108373),
            p(38.46831798998559,49.29327894290336),p(14.317580185015172,43.83101841998071)),
        new Path(-180,90,false,p(14.317580185015172,43.83101841998071),
            p(38.84930076922689,41.73107179056764),p(31.38480247035784,87.07005799823406),
            p(27.549370843898956,105.5563645568182),p(45.82827822085012,124.795130666227)),
        new Path(90,0,true,p(45.82827822085012,124.795130666227),
            p(49.04761062726261,90.1966844919786),p(10,89.44446969348304))
    };
    private SoloRoute() {}
}
