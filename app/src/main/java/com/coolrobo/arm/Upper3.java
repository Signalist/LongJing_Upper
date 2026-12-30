package com.coolrobo.arm;

import java.util.Arrays;
import java.util.HashMap;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

final class Upper3 {
    private static final String HELLO = "HELLO 5090";
    private static final double STEP = Math.PI / 360.0;
    private static final Pattern HEADER = Pattern.compile("^【Timestamp=[0-9:.]+】\\s*");
    private static final Pattern FIELD = Pattern.compile("(?:^|[,\\s])([A-Za-z_]+)=([^,\\s]+)");
    final String[] display = new String[6];
    final boolean[] eligible = new boolean[6];
    boolean verified;
    private final double[] low=new double[2], high=new double[2];
    boolean wristAllowed(double[] q) {
        if (!FiveControl.valid(q)) return false;
        for (int i=0;i<2;i++) {
            double p=FiveAxisFeedback.motor(i+4,q[i+3]);
            if (!(p>low[i]+.012 && p<high[i]-.012)) return false;
        }
        return true;
    }
    private int jog, direction;
    private long requested;
    private String after;
    private double expected;
    String note = "正在握手";
    String pending = HELLO;

    Upper3() { Arrays.fill(display, "—"); }

    static String body(String packet) {
        return HEADER.matcher(packet.trim()).replaceFirst("").trim();
    }

    private static Map<String,String> fields(String value) {
        Map<String,String> map = new HashMap<>();
        Matcher m = FIELD.matcher(value);
        while (m.find()) map.put(m.group(1), m.group(2));
        return map;
    }

    private static double number(Map<String,String> fields, String key) {
        String s = fields.get(key);
        if (s == null) return Double.NaN;
        if (s.equals("inf")) return Double.POSITIVE_INFINITY;
        if (s.equals("-inf")) return Double.NEGATIVE_INFINITY;
        try { return Double.parseDouble(s); }
        catch (NumberFormatException e) { return Double.NaN; }
    }

    private static boolean healthy(Map<String,String> f) {
        return "HIGH".equals(f.get("A_nFAULT_raw")) && "HIGH".equals(f.get("B_nFAULT_raw"))
            && "NONE".equals(f.get("Fault_latch")) && "NONE".equals(f.get("Fault_current"))
            && "NO".equals(f.get("Protected")) && "NONE".equals(f.get("A_current_sense"))
            && "NONE".equals(f.get("B_current_sense"))
            && number(f,"Von_current") >= 8 && number(f,"Von_current") <= 15;
    }

    private String status(int n) {
        return n == 4 ? "STATA?" : "STATB?";
    }

    // Only the original wrist commands may reach the BLE writer.
    static boolean allowed(String cmd) {
        return HELLO.equals(cmd) || "FAULT?".equals(cmd) || "STATA?".equals(cmd)
            || "STATB?".equals(cmd) || (cmd != null && cmd.matches("D[AB]-?0[.]008727"));
    }

    boolean refresh() {
        if (pending != null || !verified) return false;
        after = null;
        beginRead();
        return true;
    }

    private void beginRead() {
        jog = 0;
        Arrays.fill(eligible, false);
        Arrays.fill(display, "—");
        for (int i=1; i<=3; i++) display[i] = "未接入";
        pending = status(4);
        note = "正在读取关节位置";
    }

    boolean step(int axis, int dir, long now) {
        if (pending != null || !verified || axis < 4 || axis > 5 || !eligible[axis]
                || (dir != 1 && dir != -1)) return false;
        jog = axis;
        direction = dir;
        requested = now;
        pending = "FAULT?";
        note = "正在复查故障和轴状态";
        return true;
    }

    private void reject(String reason) {
        pending = null;
        note = reason;
        jog = 0;
        Arrays.fill(eligible, false);
    }

    void checkDeadline(long now) {
        if (jog != 0 && now - requested > 1500) reject("操作超时，请核对实机状态");
    }

    private static String angle(double q) {
        return String.format(Locale.ROOT, "%+.4f", q);
    }

    private void wrist(String s, int n) {
        String a = n == 4 ? "A" : "B";
        if (!s.startsWith(a + "_pos=") || !s.contains(a + "_mode=")) return;
        Map<String,String> f = fields(s);
        double p = number(f,a+"_pos"), q = FiveAxisFeedback.joint(n, p);
        boolean complete = s.endsWith(",") && f.containsKey(a+"_fault");
        display[n] = !Double.isFinite(q) || Math.abs(p) > 12.5 ? "无效" :
            "YES".equals(f.get(a+"_sleep")) ? "休眠" : angle(q);
        double lo = number(f,a+"_MIN_POS"), hi = number(f,a+"_MAX_POS");
        // ESP32 Arduino 3.3.10 dtostrf prints both signs of infinity as "inf".
        // Stock axis B is symmetric and unbounded unless a finite NVS limit is set.
        if (n == 5 && "inf".equals(f.get("B_MIN_POS")) && "inf".equals(f.get("B_MAX_POS")))
            lo = Double.NEGATIVE_INFINITY;
        low[n-4]=complete?lo:Double.NaN;
        high[n-4]=complete?hi:Double.NaN;
        eligible[n] = complete && "NO".equals(f.get(a+"_sleep")) && "POS".equals(f.get(a+"_mode"))
            && "NONE".equals(f.get(a+"_limit")) && "Perfect".equals(f.get(a+"_fault"))
            && Math.abs(number(f,a+"_vel")) <= .04 && Math.abs(number(f,a+"_target_pos")-p) <= .015
            && p > lo + .012 && p < hi - .012 && Math.abs(q) < 9.98 && Math.abs(p) < 12.48;
        if (jog != 0) {
            if (!eligible[n]) { reject("点动已取消，请检查模式、限位、速度和回包完整性"); return; }
            double delta = direction * (n == 4 ? STEP : -STEP);
            expected = p + delta;
            pending = String.format(Locale.ROOT, "D%s%.6f", a, delta);
        } else {
            if (!complete) after = "状态被截断，检查 BLE MTU。该轴点动已锁定";
            next(n);
        }
    }

    private void next(int n) {
        pending = n == 5 ? null : status(n+1);
        if (pending == null) note = after != null ? after : "读取完成，角度为单次快照";
    }

    // One BLE notification is one firmware reply, including any embedded newlines.
    // Return false for unsolicited broadcasts; never advance a request on those.
    boolean receive(String packet, long now) {
        String s = body(packet);
        if (s.contains("Protection triggered")) { reject("控制板进入保护，请检查实机"); return true; }
        if (pending == null || s.isEmpty()) return false;
        String cmd = pending;
        checkDeadline(now);
        if (pending == null) return true;
        if (s.startsWith("ERR")) {
            reject("板端拒绝 · " + s);
        } else if (cmd.equals(HELLO)) {
            if (!s.equals("Hello wxy")) return false;
            verified = true;
            beginRead();
        } else if (cmd.equals("FAULT?")) {
            if (!s.startsWith("A_nFAULT_raw=")) return false;
            if (!healthy(fields(s))) reject("故障或电压检查未通过，已锁定点动");
            else pending = status(jog);
        } else if (cmd.startsWith("STAT")) {
            wrist(s, cmd.equals("STATA?") ? 4 : 5);
        } else if (cmd.startsWith("D")) {
            String key = "P" + cmd.charAt(1);
            if (!s.startsWith("OK, " + key + "=")) return false;
            double target = number(fields(s),key);
            if (!Double.isFinite(target) || Math.abs(target-expected) > .004) {
                reject("返回目标与预期不符，请检查机械臂"); return true;
            }
            after = "腕部目标已接收，请核对实际角度";
            beginRead();
        }
        return !cmd.equals(pending);
    }
}
