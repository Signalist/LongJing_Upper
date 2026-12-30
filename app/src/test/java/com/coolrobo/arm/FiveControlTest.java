package com.coolrobo.arm;

import org.junit.Test;
import static org.junit.Assert.*;

public class FiveControlTest {
    @Test public void oldModelReferenceAtZero() {
        double[] q=new double[5];
        assertArrayEquals(new double[]{0,-.9178161621,.9688879848,.00609415257,-.000386223197},
            FiveControl.gravity(q),2e-6);
        FiveControl.Output o=new FiveControl().step(false,q,q,0);
        assertArrayEquals(new double[]{-.9,1.2449454069,2.2,1.57,-.92},o.position,1e-8);
        assertArrayEquals(new double[]{0,.9178161621,.9688879848,0,0},o.torque,2e-6);
    }

    @Test public void synchronizedQuinticHasBoundedRateAndExactEnds() {
        double[] a={0,0,0,0,0}, b={1,-.3,.4,1.5,-2};
        FiveControl.Plan p=new FiveControl.Plan(a,b);
        assertEquals(12.5,p.seconds,1e-8);
        assertArrayEquals(a,p.at(-1),0);
        assertArrayEquals(b,p.at(p.seconds),0);
        assertArrayEquals(new double[]{.5,-.15,.2,.75,-1},p.at(p.seconds/2),1e-10);
        double[] prev=a;
        for(int i=1;i<=1250;i++) {
            double[] q=p.at(i*.01);
            assertTrue(FiveControl.distance(q,prev)<=.003000001);
            prev=q;
        }
    }

    @Test public void dragUsesMeasuredPoseAndResetsRamp() {
        double[] q={.2,.1,.5,.4,-.3};
        FiveControl model=new FiveControl();
        FiveControl.Output first=model.step(false,q,q,0);
        assertEquals(0,first.kp[3],0);
        FiveControl.Output normal=model.step(false,q,q,1000);
        assertEquals(2,normal.kp[3],0);
        assertTrue(Math.abs(normal.torque[3])<=.0002);
        FiveControl.Output drag=model.step(true,q,new double[5],1010);
        assertArrayEquals(first.position,drag.position,0);
        assertEquals(normal.torque[2]-.1,drag.torque[2],1e-9);
        assertEquals(0,drag.torque[4],0);
        assertEquals(.05,drag.kp[0],0);
        assertEquals(.025,drag.fade(1).kp[0],1e-9);
        assertArrayEquals(new double[5],drag.fade(2).torque,0);
    }

    @Test public void invalidPosesAndTrackingErrorsFailClosed() {
        double[] q=new double[5];
        for(double x:new double[]{Double.NaN,Double.POSITIVE_INFINITY,3}) {
            double[] bad={x,0,0,0,0};
            assertThrows(IllegalArgumentException.class,()->new FiveControl.Plan(q,bad));
        }
        FiveControl c=new FiveControl();
        c.step(false,q,q,100);
        assertThrows(IllegalArgumentException.class,()->c.step(false,q,q,99));
        assertThrows(IllegalArgumentException.class,()->c.step(false,q,new double[]{.21,0,0,0,0},110));
    }

    @Test public void importRequiresAllFiveRecentSamples() {
        FiveAxisFeedback f=new FiveAxisFeedback();
        assertNull(f.snapshot(10));
        for(int i=1;i<=5;i++) f.seen[i]=20;
        assertArrayEquals(new double[5],f.snapshot(35),0);
        f.seen[2]=5;
        assertNull(f.snapshot(1010));
    }
}
