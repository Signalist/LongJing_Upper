// Offline tests for UpperFOC framing and board position readback. Author: Codex
package com.coolrobo.arm;

import java.nio.charset.StandardCharsets;
import java.util.*;
import org.junit.Test;
import static org.junit.Assert.*;

public class ProtocolTest {
    @Test public void upper3UsesOnlyPassiveModeWithBothCharacteristics() {
        assertEquals(Protocol.Mode.PASSIVE, Protocol.mode("Upper3.0-FOC", true, true));
        assertEquals(Protocol.Mode.MISMATCH, Protocol.mode("Upper3.0-FOC", false, true));
        assertEquals(Protocol.Mode.MISMATCH, Protocol.mode("Upper3.0-FOC", true, false));
        assertEquals(Protocol.Mode.MISMATCH, Protocol.mode("Upper3.0-FOC", false, false));
        assertEquals(UUID.fromString("19161916-1916-1916-1916-aabbccdd0000"), Protocol.SERVICE);
        assertEquals(UUID.fromString("19161916-1916-1916-1916-aabbccdd0001"), Protocol.RX);
        assertEquals(UUID.fromString("19161916-1916-1916-1916-aabbccdd0002"), Protocol.TX);
    }

    @Test public void sharedUuidsAreNotProofOfLegacySupport() {
        assertEquals(Protocol.Mode.PASSIVE, Protocol.mode("", true, true));
        assertEquals(Protocol.Mode.MANUAL, Protocol.mode("Upper", true, true));
        assertEquals(Protocol.Mode.LEGACY_OPTION, Protocol.mode("Upper1.1-FOC", true, true));
        assertEquals(Protocol.Mode.MANUAL, Protocol.mode("Upper1.1-FOC", false, true));
    }

    @Test public void previewKeepsTextAndBinaryDistinct() {
        assertEquals("OK\\r\\n", Protocol.preview("OK\r\n".getBytes(StandardCharsets.US_ASCII)));
        assertEquals("AA 00 11 FF", Protocol.preview(new byte[]{(byte)0xAA,0,0x11,(byte)0xFF}));
        assertTrue(Protocol.preview(new byte[512]).endsWith("…"));
    }

    @Test public void onlyKnownReadOnlyCommandsAreEncoded() {
        List<String> commands = new ArrayList<>();
        for (Protocol.Query q : Protocol.Query.values())
            commands.add(new String(q.bytes(), StandardCharsets.US_ASCII));
        assertEquals(Arrays.asList("HELLO 5090\n", "STAT?\n", "LIMIT?\n", "FAULT?\n"), commands);
    }

    @Test public void everyPossibleSplitAndMultipleLines() {
        byte[] bytes = "Running\r\n[120] Hello wxy\rA_pos=-0.10, B_pos=1.2\n".getBytes(StandardCharsets.US_ASCII);
        for (int i = 0; i <= bytes.length; i++) {
            Protocol.Lines lines = new Protocol.Lines();
            List<String> got = new ArrayList<>();
            lines.accept(Arrays.copyOfRange(bytes, 0, i), got::add);
            lines.accept(Arrays.copyOfRange(bytes, i, bytes.length), got::add);
            assertEquals(Arrays.asList("Running", "[120] Hello wxy", "A_pos=-0.10, B_pos=1.2"), got);
        }
    }

    @Test public void oversizedLineIsDiscardedUntilDelimiter() {
        Protocol.Lines lines = new Protocol.Lines();
        List<String> got = new ArrayList<>();
        lines.accept(new byte[4100], got::add);
        lines.accept("Hello wxy\nRunning\n".getBytes(StandardCharsets.US_ASCII), got::add);
        assertEquals(Collections.singletonList("Running"), got);
    }

    @Test public void requireExpectedHandshake() {
        assertTrue(Protocol.Query.HELLO.reply.matcher("[12:00:00] Hello wxy").find());
        assertFalse(Protocol.Query.HELLO.reply.matcher("No I'm 5090").find());
        assertFalse(Protocol.Query.HELLO.reply.matcher("Hello wxyX").find());
        assertFalse(Protocol.Query.HELLO.reply.matcher("HELLO 5090").find());
    }

    @Test public void onlyUsePairedFiniteRawPositions() {
        Protocol.Snapshot s = new Protocol.Snapshot();
        assertFalse(s.add("A_pos=NaN, B_pos=0.9"));
        assertFalse(s.add("A_pos=0.1, B_pos=Infinity"));
        assertFalse(s.add("A_pos=invalid, B_pos=0"));
        assertFalse(s.add("A_pos=-0.1500, A_vel=0"));
        assertFalse(s.add("C_pos=12, B_target_pos=0.4"));
        assertTrue(s.add("B_pos=1.2345, B_vel=0"));
        assertEquals(-0.15, s.a, 1e-8);
        assertEquals(1.2345, s.b, 1e-8);
        assertFalse(s.add("A_pos=0.1"));
    }
}
