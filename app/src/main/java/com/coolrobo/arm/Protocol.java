// Upper3 BLE profile and legacy Upper1.1 read-only commands. Author: Codex
package com.coolrobo.arm;

import java.nio.charset.StandardCharsets;
import java.util.UUID;
import java.util.function.Consumer;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

final class Protocol {
    static final String DEVICE = "Upper3.0-FOC";
    static final String LEGACY_DEVICE = "Upper1.1-FOC";
    private static final String BASE = "19161916-1916-1916-1916-aabbccdd000";
    static final UUID SERVICE = UUID.fromString(BASE + "0");
    static final UUID RX = UUID.fromString(BASE + "1");
    static final UUID TX = UUID.fromString(BASE + "2");
    static final UUID CCCD = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb");

    enum Mode { PASSIVE, LEGACY_OPTION, MANUAL, MISMATCH }

    // Both generations share UUIDs. Never infer support for text commands from UUIDs.
    static Mode mode(String name, boolean writableRx, boolean subscribableTx) {
        if (DEVICE.equals(name))
            return writableRx && subscribableTx ? Mode.PASSIVE : Mode.MISMATCH;
        if (LEGACY_DEVICE.equals(name) && writableRx && subscribableTx)
            return Mode.LEGACY_OPTION;
        if ((name == null || name.isEmpty()) && writableRx && subscribableTx)
            return Mode.PASSIVE;
        return Mode.MANUAL;
    }

    static String preview(byte[] data) {
        boolean text = true;
        for (byte b : data) {
            if ((b < 32 || b > 126) && b != '\r' && b != '\n' && b != '\t') text = false;
        }
        int n = Math.min(data.length, text ? 96 : 24);
        StringBuilder value = new StringBuilder();
        if (text) {
            value.append(new String(data, 0, n, StandardCharsets.US_ASCII)
                .replace("\r", "\\r").replace("\n", "\\n"));
        } else {
            for (int i = 0; i < n; i++)
                value.append(String.format(java.util.Locale.ROOT, "%02X ", data[i] & 255));
        }
        if (data.length > n) value.append('…');
        return value.toString().trim();
    }

    enum Query {
        HELLO("HELLO 5090", "(?:^|\\s|\\])Hello wxy$"),
        STATUS("STAT?", "\\bA_pos="),
        LIMITS("LIMIT?", "\\bA_MAX_VEL="),
        FAULT("FAULT?", "\\bFault_latch=");

        final String command;
        final Pattern reply;

        Query(String command, String reply) {
            this.command = command;
            this.reply = Pattern.compile(reply);
        }

        byte[] bytes() {
            return (command + "\n").getBytes(StandardCharsets.US_ASCII);
        }
    }

    // GATT notifications do not necessarily coincide with line boundaries.
    static final class Lines {
        private final StringBuilder buffer = new StringBuilder();
        private boolean overflow;

        void accept(byte[] data, Consumer<String> onLine) {
            for (byte b : data) {
                if (b == '\r' || b == '\n') {
                    String line = buffer.toString().trim();
                    buffer.setLength(0);
                    if (!overflow && !line.isEmpty()) onLine.accept(line);
                    overflow = false;
                } else if (buffer.length() >= 4096) {
                    overflow = true;
                } else {
                    buffer.append((char) (b & 255));
                }
            }
        }
    }

    private static final Pattern POSITION = Pattern.compile(
        "\\b([AB])_pos=\\s*([^,\\s]+)");

    static final class Snapshot {
        Double a, b;

        boolean add(String line) {
            Matcher m = POSITION.matcher(line);
            while (m.find()) {
                if (m.group(1).equals("A")) {
                    a = number(m.group(2));
                    b = null;
                } else {
                    b = number(m.group(2));
                }
            }
            return a != null && b != null;
        }

        private Double number(String s) {
            try {
                double value = Double.parseDouble(s);
                if (Double.isFinite(value)) return value;
            } catch (NumberFormatException ignored) {
                // Reject incomplete or non-numeric samples.
            }
            return null;
        }
    }
}
