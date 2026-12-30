package com.coolrobo.arm;

import java.io.*;
import java.util.concurrent.TimeUnit;
import org.junit.Test;
import org.junit.Assume;
import static org.junit.Assert.*;

public class CanSessionTest {
    @Test public void worksheetEncodingAndLimits() {
        assertEquals("TX,7FF,0400CC0000000000",CanFrames.query(0).split("\n")[3]);
        assertEquals("TX,004,FFFFFFFFFFFFFFFC",CanFrames.power(true).split("\n")[3]);
        assertEquals("TX,005,FFFFFFFFFFFFFFFD",CanFrames.power(false).split("\n")[4]);
        assertEquals(119,CanFrames.power(false).length());
        assertEquals(71,CanFrames.query(9).length());
        assertThrows(IllegalArgumentException.class,()->CanFrames.decode("RX,014,047FFF7FF7FF0000",5));
        assertThrows(IllegalArgumentException.class,()->CanFrames.decode("RX,011,027FFF7FF7FF0000",1));
        assertThrows(IllegalArgumentException.class,()->CanFrames.decode("RX,011,017FFF7FF7FF00XX",1));
    }

    @Test public void noEnableWithoutReadOrOnStaleReply() {
        CanSession c=new CanSession();
        c.start(100); assertTrue(c.idle());
        c.read(); c.next(100);
        assertThrows(IllegalStateException.class,()->c.next(105));
        assertThrows(IllegalArgumentException.class,()->c.receive("",710));
        c.fault("timeout");
        assertTrue(c.idle()); assertFalse(c.canStart);
    }

    @Test public void latePhoneCannotContinueWritingTargets() {
        CanSession c=new CanSession();
        c.phase=CanSession.Phase.HOLD;
        c.lastDrive=100; c.received=112;
        assertThrows(IllegalArgumentException.class,()->c.next(126));
        assertFalse(c.waiting);
        c.fault("控制超时");
        assertTrue(c.note.contains("失能未确认"));
        assertTrue(c.idle());
        assertFalse(c.canStart);
    }

    private Process child;
    private PrintWriter tx;
    private BufferedReader rx;
    private CanSession c;
    private long time;
    private void cycle() throws Exception {
        String frame=c.next(time);
        String[] lines=frame.split("\n");
        assertTrue(lines.length==3 || lines.length==5);
        tx.println(time+" "+lines.length); tx.println(frame);
        StringBuilder packet=new StringBuilder();
        for(int i=0;i<lines.length;i++) {
            String line=rx.readLine();
            assertNotNull("gateway stopped",line);
            assertFalse(line+" at "+time+" "+frame,line.startsWith("ERR"));
            if(i>0) packet.append('\n');
            packet.append(line);
        }
        c.receive(packet.toString(),time+6);
        time+=10;
    }
    private void start(int channel) throws Exception {
        child=new ProcessBuilder(System.getProperty("gateway"),String.valueOf(channel)).redirectError(ProcessBuilder.Redirect.INHERIT).start();
        tx=new PrintWriter(child.getOutputStream(),true);
        rx=new BufferedReader(new InputStreamReader(child.getInputStream()));
        time=200;
        c=new CanSession(); c.read();cycle();
        assertTrue(c.canStart);
        c.start(time);
        for(int i=0;i<18;i++) cycle();
        assertEquals(CanSession.Phase.HOLD,c.phase);
        for(int i=0;i<25;i++) cycle();
    }
    private void finish() throws Exception {
        tx.close();
        assertTrue(child.waitFor(3,TimeUnit.SECONDS));
        assertEquals(0,child.exitValue());
    }

    @Test(timeout=30000) public void usbSerialCycle() throws Exception { roundTrip(0); }
    @Test(timeout=30000) public void androidBleCycle() throws Exception { roundTrip(1); }
    @Test(timeout=30000) public void wifiTcpCycle() throws Exception { roundTrip(2); }
    @Test(timeout=30000) public void lowerTextCycle() throws Exception { roundTrip(3); }
    @Test(timeout=30000) public void lowerNativeCycle() throws Exception { roundTrip(4); }

    private void roundTrip(int channel) throws Exception {
        Assume.assumeNotNull(System.getProperty("gateway"));
        try {
            start(channel);
            c.goal=new double[]{.2,-.1,.3,.2,-.2}; c.move(time);
            for(int i=0;i<230;i++) cycle();
            assertEquals(CanSession.Phase.HOLD,c.phase);
            assertEquals("到达目标，保持中",c.note);
            assertArrayEquals(new double[]{.2,-.1,.3,.2,-.2},c.q,.001);
            c.drag();cycle();assertEquals(.05,c.output.kp[0],1e-9);
            c.hold();cycle();assertEquals(8,c.output.kp[0],1e-9);
            c.exit(time);
            for(int i=0;i<=200;i++) cycle();
            assertTrue(c.idle()); assertTrue(c.note.contains("失能反馈已确认"));
            finish();
        } finally {if(child!=null) child.destroy();}
    }

    @Test(timeout=90000) public void gatewayStopConditions() throws Exception {
        Assume.assumeNotNull(System.getProperty("gateway"));
        try {
            for(long fault:new long[]{1,2,3,4,5,6,7,8,10000}) {
                start(1);
                tx.println(fault+" 0");
                assertEquals("STOPPED",rx.readLine());
                finish();
            }
        } finally {if(child!=null) child.destroy();}
    }
}
