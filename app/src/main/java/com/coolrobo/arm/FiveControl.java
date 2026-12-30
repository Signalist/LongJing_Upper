package com.coolrobo.arm;

/** Android-side model for the 10.24 arm. SI units, J1..J5 at indices 0..4.
 * Pure calculation. No radio, no implicit simulation of motor feedback. */
final class FiveControl {
    private static final double[] MIN = {-2.8,-1.57,-.707,-10,-10};
    private static final double[] MAX = {2.8,1.57,3.14,10,10};
    private static final double[][] KP = {{8,30,20,2,1},{.05,12,12,.5,.6}};
    private static final double[][] KD = {{2,2,2,.02,.03},{.03,.3,.03,.03,.05}};
    private static final double[] LIMIT = {10,10,10,.14,.03};

    static boolean valid(double[] q) {
        if (q == null || q.length != 5) return false;
        for (int i=0;i<5;i++) if (!(q[i]>=MIN[i] && q[i]<=MAX[i])) return false;
        return true;
    }

    static double distance(double[] a, double[] b) {
        if (!valid(a) || !valid(b)) throw new IllegalArgumentException("关节超限");
        double d=0;
        for (int i=0;i<5;i++) d=Math.max(d,Math.abs(a[i]-b[i]));
        return d;
    }

    static double blend(double u) {
        if (u<=0) return 0;
        if (u>=1) return 1;
        if (u>.5) return 1-blend(1-u);
        return u*u*u*(10+u*(-15+6*u));
    }

    static final class Plan {
        private final double[] start, goal;
        final double seconds;
        Plan(double[] start, double[] goal) {
            double d=distance(start,goal);
            // Quintic peak velocity, acceleration and jerk limits: .3, .6, 4.
            seconds=Math.max(Math.max(1,1.875*d/.3),
                    Math.max(Math.sqrt(10/Math.sqrt(3)*d/.6), Math.cbrt(60*d/4)));
            if (seconds>120) throw new IllegalArgumentException("轨迹超过 120 秒");
            this.start=start.clone();
            this.goal=goal.clone();
        }

        double[] at(double t) {
            if (!Double.isFinite(t)) throw new IllegalArgumentException("时间无效");
            if (t<=0) return start.clone();
            if (t>=seconds) return goal.clone();
            double s=blend(t/seconds);
            double[] p=new double[5];
            for(int i=0;i<5;i++) p[i]=start[i]+s*(goal[i]-start[i]);
            return p;
        }
    }

    // Each row: translation, fixed rotation (wxyz), local axis, COM, mass.
    // Last body is fixed to J5. Parameters from 10.24 (2e02859).
    private static final double[][] LINKS={
        {0,0,.0645, 1,0,0,0, 0,0,1, .00940934,-.00121888,.0167427,.149231},
        {.0267,0,.04, 0,0,-.707107,-.707107, 0,0,-1, .1812258,.00800811,.000390458,.306621},
        {.192998,.051,.000535, 3.91996e-11,-3.91996e-11,.707107,-.707107, 0,1,0, .0512582,.000567476,-.00591241,.231448},
        {.194076,.000749998,-.0449712, .0413574,.705896,-.705896,-.0413574, 0,0,1, .0411071,-5.20173e-6,.0378165,.0554733},
        {.0495,0,.11, .5,.5,-.5,-.5, 0,0,1, -.0155971,-6.0901e-6,.0266912,.0416713},
        {-.011,0,.072, .5,.5,.5,.5, 0,0,0, 4.93207e-5,1.46589e-6,.0126118,.38}
    };

    private static double[] multiply(double[] a,double w,double x,double y,double z) {
        return new double[]{a[0]*w-a[1]*x-a[2]*y-a[3]*z,
            a[0]*x+a[1]*w+a[2]*z-a[3]*y, a[0]*y-a[1]*z+a[2]*w+a[3]*x,
            a[0]*z+a[1]*y-a[2]*x+a[3]*w};
    }

    // Only world X,Y are needed for torque about an axis under a vertical load.
    private static double[] xy(double[] r,double[] v,int k) {
        double w=r[0], x=r[1], y=r[2], z=r[3], a=v[k], b=v[k+1], c=v[k+2];
        double s=2/(w*w+x*x+y*y+z*z);
        return new double[]{a+s*((x*y-w*z)*b+(x*z+w*y)*c-(y*y+z*z)*a),
                            b+s*((x*y+w*z)*a+(y*z-w*x)*c-(x*x+z*z)*b)};
    }

    static double[] gravity(double[] q) {
        if (!valid(q)) throw new IllegalArgumentException("姿态无效");
        double[] tau=new double[5], ox=new double[5], oy=new double[5], r={1,0,0,0};
        double[][] axis=new double[5][];
        double x=0,y=0;
        for(int i=0;i<LINKS.length;i++) {
            double[] l=LINKS[i], p=xy(r,l,0);
            x+=p[0]; y+=p[1];
            r=multiply(r,l[3],l[4],l[5],l[6]);
            if (i<5) {
                ox[i]=x; oy[i]=y; axis[i]=xy(r,l,7);
                double h=q[i]/2, s=Math.sin(h);
                r=multiply(r,Math.cos(h),s*l[7],s*l[8],s*l[9]);
            }
            double[] com=xy(r,l,10);
            for(int j=0;j<=i && j<5;j++)
                tau[j]+=9.81*l[13]*(axis[j][0]*(y+com[1]-oy[j])-axis[j][1]*(x+com[0]-ox[j]));
        }
        return tau;
    }

    static final class Output {
        final double[] position=new double[5], kp=new double[5], kd=new double[5], torque=new double[5];
        Output fade(double elapsedSeconds) {
            if (!Double.isFinite(elapsedSeconds)) throw new IllegalArgumentException("时间无效");
            double scale=1-blend(elapsedSeconds/2);
            Output out=new Output();
            for(int i=0;i<5;i++) {
                out.position[i]=position[i]; out.kp[i]=kp[i]*scale;
                out.kd[i]=kd[i]*scale; out.torque[i]=torque[i]*scale;
            }
            return out;
        }
    }

    private long start, last=-1;
    private boolean dragging;
    private final double[] previous=new double[5];
    Output step(boolean drag, double[] q, double[] target, long ms) {
        if (ms<0 || ms<last || distance(q,drag?q:target)>.20)
            throw new IllegalArgumentException("时间或跟踪误差超限");
        if (last<0 || dragging!=drag) {
            start=last=ms;
            dragging=drag;
            java.util.Arrays.fill(previous,0);
        }
        double ramp=Math.min(1,(ms-start)*.001), dt=Math.min(.01,(ms-last)*.001);
        last=ms;
        double[] g=gravity(q);
        Output out=new Output();
        int mode=drag?1:0;
        for(int i=0;i<5;i++) {
            double tau=g[i]+(drag && i==2 ? -.1 : 0);
            if (i>=3) {
                double desired=clamp(tau*(i==4?10:1)*ramp,LIMIT[i]);
                previous[i]+=clamp(desired-previous[i],(i==3?.02:.006)*dt);
                tau=previous[i];
            }
            out.position[i]=FiveAxisFeedback.motor(i+1,drag?q[i]:target[i]);
            out.kp[i]=KP[mode][i]*(i>=3?ramp:1);
            out.kd[i]=KD[mode][i]*(i>=3&&!drag?ramp:1);
            out.torque[i]=FiveAxisFeedback.direction(i+1)*tau;
            if (!(Math.abs(out.position[i])<=12.5 && Math.abs(tau)<=LIMIT[i]))
                throw new IllegalArgumentException("电机量程超限");
        }
        return out;
    }

    private static double clamp(double x,double limit) {
        return Math.max(-limit,Math.min(limit,x));
    }
}
