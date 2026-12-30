package com.coolrobo.arm;

import org.junit.Test;
import static org.junit.Assert.*;

public class Upper3Test {
    static final String TIME = "\n\n【Timestamp=00:00:15.193】\n";
    static final String FAULT = TIME + "A_nFAULT_raw=HIGH, B_nFAULT_raw=HIGH, Fault_check=DISABLED, "
        + "Fault_latch=NONE, Fault_current=NONE, Protected=NO, \nVon_current=12.02, "
        + "A_current_sense=NONE, B_current_sense=NONE";
    static final String A = TIME + "A_pos=0.5000, A_vel=0.0000, A_mode=POS, \nA_target_pos=0.5000, "
        + "A_MAX_POS=7.2000, A_MIN_POS=-7.2000, \nA_limit=NONE, A_sleep=NO, A_fault=Perfect,\n";
    static final String B = A.replace("A_","B_").replace("-7.2000","inf").replace("7.2000","inf");

    private Upper3 open() {
        Upper3 u = new Upper3();
        assertEquals("HELLO 5090",u.pending);
        assertFalse(u.receive(TIME+"Running", 1));
        assertTrue(u.receive(TIME+"Hello wxy", 2));
        assertEquals("STATA?",u.pending);
        u.receive(A,7);
        assertEquals("STATB?",u.pending);
        u.receive(B,8);
        assertNull(u.pending);
        return u;
    }

    @Test public void stockWristAndJointDirection() {
        Upper3 u = open();
        assertFalse(u.step(1,1,10));
        assertEquals("-1.0700",u.display[4]);
        assertEquals("-1.4200",u.display[5]);
        assertTrue(u.step(5,1,10));
        assertFalse(u.step(5,1,11));
        assertEquals("FAULT?",u.pending);
        u.receive(FAULT,12);
        assertEquals("STATB?",u.pending);
        u.receive(B,13);
        assertEquals("DB-0.008727",u.pending);
        assertFalse(u.receive(TIME+"OK, PA=0.4913",14));
        u.receive(TIME+"OK, PB=0.4913",15);
        assertEquals("STATA?",u.pending);
    }

    @Test public void truncatedOrUnsafeStatusNeverStartsMotion() {
        for (String bad : new String[]{A.replace("POS,","MIT,"),A.replace("NO","YES"),
                A.replace("Perfect","A"), A.replace("NONE","UPPER"), A.replace("0.0000","0.5000"),
                A.replace("0.5000","NaN"), A.substring(0,A.indexOf("A_limit"))}) {
            Upper3 u = open();
            assertTrue(u.step(4,1,9));
            u.receive(FAULT,10);
            u.receive(bad,11);
            assertNull(u.pending);
            assertFalse(u.eligible[4]);
        }
    }

    @Test public void badFaultDataBlocksStep() {
        for (String bad : new String[]{FAULT.replace("HIGH","LOW"), FAULT.replace("12.02","7.1"),
                FAULT.replace("NONE","INVALID"), FAULT.substring(0,85)}) {
            Upper3 u = open();
            u.step(4,1,10);
            u.receive(bad,20);
            assertNull(u.pending);
        }
    }

    @Test public void staleOrDuplicateOperationsDoNotReplay() {
        Upper3 u = open();
        u.step(4,1,10);
        u.receive(FAULT,11);
        u.receive(A,1700);
        assertNull(u.pending);
        assertFalse(u.receive(A,1800));
        assertFalse(u.step(4,1,1801));
    }

    @Test public void wristLimitsApplyInMotorCoordinates() {
        Upper3 u=open();
        assertTrue(u.wristAllowed(new double[]{0,0,0,0,9}));
        assertFalse(u.wristAllowed(new double[]{0,0,0,6,0}));
        u.refresh();u.receive(A.substring(0,A.indexOf("A_limit")),60);u.receive(B,61);
        assertFalse(u.wristAllowed(new double[5]));
    }

    @Test public void onlyStockCommandsReachTheWire() {
        for (String cmd : new String[]{"HELLO 5090","STATA?","STATB?","FAULT?",
                "DA0.008727","DA-0.008727","DB0.008727","DB-0.008727"})
            assertTrue(Upper3.allowed(cmd));
        for (String cmd : new String[]{null,"ARM?","R1?","J2+","FREAD","FSTART","FM,0,0,0,0,0",
                "DA0.1","DA0.008727\nREBOOT","TA1","TX,001,FFFFFFFFFFFFFFFC"})
            assertFalse(Upper3.allowed(cmd));
        Upper3 u=open();
        for(int n=1;n<=3;n++) assertFalse(u.step(n,1,1));
        assertTrue(u.refresh());
        assertEquals("STATA?",u.pending);
    }
}
