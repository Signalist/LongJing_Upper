// Passive decoder for the 10.24 USB-CAN gateway's RX stream. Author: Codex
package com.coolrobo.arm;

import java.util.Locale;

final class FiveAxisFeedback {
    // Index 0 is unused. Offsets are from 10.24 at 2e02859, not master.
    private static final int[] SIGN = {0, 1, -1, 1, 1, -1};
    private static final double[] OFFSET = {0, 0.9, 1.2449454069137573, -2.2, -1.57, -0.92};
    private final byte[] frame = new byte[16];
    private int count;
    private final StringBuilder capture = new StringBuilder();
    final double[] radians = new double[6];
    final long[] seen = new long[6];
    long packets, matches;

    void accept(byte[] bytes, long now) {
        packets++;
        if (capture.length() < 4096) {
            for (byte b : bytes) {
                capture.append("0123456789ABCDEF".charAt((b & 255) >>> 4));
                capture.append("0123456789ABCDEF".charAt(b & 15));
                capture.append(' ');
            }
            capture.append('\n');
        }
        for (byte b : bytes) {
            if (count == 0 && (b & 255) != 0xaa) continue;
            frame[count++] = b;
            if (count < frame.length) continue;
            if (frame[15] == 0x55) {
                decode(now);
                count = 0;
            } else {
                int skip = 1;
                while (skip < count && (frame[skip] & 255) != 0xaa) skip++;
                count -= skip;
                System.arraycopy(frame, skip, frame, 0, count);
            }
        }
    }

    private void decode(long now) {
        if (frame[1] != 0x11 || frame[4] != 0 || frame[5] != 0 || frame[6] != 0) return;
        int node = frame[3] - 0x10;
        if (node < 1 || node > 5 || (frame[7] & 15) != node) return;
        if (frame[7] == node && frame[8] == 0 && (frame[9] == 0x33 || frame[9] == 0x55)) return;
        int code = ((frame[8] & 255) << 8) | (frame[9] & 255);
        radians[node] = joint(node, code * 25.0 / 65535.0 - 12.5);
        seen[node] = now;
        matches++;
    }

    static double joint(int node, double position) {
        return SIGN[node] * position + OFFSET[node];
    }

    static int direction(int node) { return SIGN[node]; }

    static double motor(int node, double q) {
        return SIGN[node]*(q-OFFSET[node]);
    }

    double[] snapshot(long now) {
        double[] pose=new double[5];
        for (int n=1;n<=5;n++) {
            if (seen[n]==0 || now<seen[n] || now-seen[n]>1000) return null;
            pose[n-1]=radians[n];
        }
        return FiveControl.valid(pose)?pose:null;
    }

    String display(int node, long now) {
        if (seen[node] == 0) return "—";
        if (now - seen[node] > 1000) return "已过期";
        return String.format(Locale.ROOT, "%.4f", radians[node]);
    }

    String report() {
        return "10.24 / notifications=" + packets + " / matched=" + matches + "\n" + capture;
    }
}
