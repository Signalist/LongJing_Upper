// 10.24 gateway parsing without a connected device. Author: Codex
package com.coolrobo.arm;

import java.util.Arrays;
import org.junit.Test;
import static org.junit.Assert.*;

public class FiveAxisFeedbackTest {
    private byte[] frame(int n) {
        return new byte[] {(byte)0xaa, 0x11, 0, (byte)(16 + n), 0, 0, 0,
            (byte)(16 + n), (byte)0x80, 0, 0, 0, 0, 0, 0, 0x55};
    }

    @Test public void allSplitsAndFiveMappings() {
        byte[] data = new byte[80];
        for (int n = 1; n <= 5; n++) System.arraycopy(frame(n), 0, data, 16*(n-1), 16);
        double p = 12.5 / 65535;
        for (int i = 0; i <= 80; i++) {
            FiveAxisFeedback f = new FiveAxisFeedback();
            f.accept(Arrays.copyOfRange(data, 0, i), 42);
            f.accept(Arrays.copyOfRange(data, i, data.length), 43);
            assertEquals(5, f.matches);
            assertArrayEquals(new double[]{0, 0.9+p, 1.2449454069137573-p,
                -2.2+p, -1.57+p, -0.92-p}, f.radians, 1e-10);
        }
    }

    @Test public void noiseRegisterAndMismatchedId() {
        FiveAxisFeedback f = new FiveAxisFeedback();
        byte[] register = frame(3);
        register[7] = 3;
        register[8] = 0;
        register[9] = 0x33;
        f.accept(register, 50);
        byte[] other = frame(1);
        other[3] = 0x12;
        f.accept(other, 50);
        f.accept(frame(6), 50);
        assertEquals(0, f.matches);
        f.accept(new byte[]{0, 1, (byte)0xaa, 3}, 50);
        f.accept(frame(4), 50);
        assertEquals(1, f.matches);
    }

    @Test public void perAxisExpirationAndBoundedCapture() {
        FiveAxisFeedback f = new FiveAxisFeedback();
        assertEquals("—", f.display(3, 500));
        f.accept(frame(3), 500);
        for (int i = 1; i < 500; i++) f.accept(frame(5), 2000);
        assertEquals("已过期", f.display(3, 2000));
        assertEquals("-0.9202", f.display(5, 2000));
        assertTrue(f.report().length() < 5000);
    }
}
