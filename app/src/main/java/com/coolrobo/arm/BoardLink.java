// Original commands run on the UI thread. The CAN cycle owns a dedicated GATT handler.
package com.coolrobo.arm;

import android.annotation.SuppressLint;
import android.bluetooth.*;
import android.os.Build;
import android.os.Handler;
import android.os.Looper;

import static android.bluetooth.BluetoothGattCharacteristic.*;
import static com.coolrobo.arm.Protocol.Query;

@SuppressLint("MissingPermission")
@SuppressWarnings("deprecation")
final class BoardLink extends BluetoothGattCallback {
    private final MainActivity screen;
    private final String advertisedName;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final Handler timer = new Handler(Looper.getMainLooper());
    private final Protocol.Lines lines = new Protocol.Lines();
    private volatile BluetoothGatt gatt;
    private final android.os.HandlerThread worker=new android.os.HandlerThread("Upper-CAN",
            android.os.Process.THREAD_PRIORITY_DISPLAY);
    private Handler bus;
    private volatile boolean usingCan;
    private int mtu=23;
    private final CanSession can=new CanSession();
    private boolean sentCan, gotCan;
    private long lastPaint;
    private CanSession.Phase painted;
    private static long now() {return android.os.SystemClock.elapsedRealtime();}

    private BluetoothGattCharacteristic rx, tx;
    private Query pending;
    private Protocol.Snapshot sample;
    private boolean writing, answered, verified, legacy;
    private Upper3 upper;
    private boolean discovering;
    private String sent;

    BoardLink(MainActivity screen, String advertisedName) {
        this.screen = screen;
        this.advertisedName = advertisedName;
    }

    void connect(BluetoothDevice device) {
        worker.start();
        bus=new Handler(worker.getLooper());
        gatt = device.connectGatt(screen, false, this, BluetoothDevice.TRANSPORT_LE,
                BluetoothDevice.PHY_LE_1M_MASK, bus);
        if (gatt == null) fail("无法创建蓝牙连接");
        else timeout("连接超时，请检查设备和距离", 15000);
    }

    private void timeout(String message, int ms) {
        timer.removeCallbacksAndMessages(null);
        timer.postDelayed(() -> fail(message), ms);
    }

    void close() {
        timer.removeCallbacksAndMessages(null);
        BluetoothGatt old = gatt;
        gatt = null;
        if (bus!=null) {bus.removeCallbacksAndMessages(null);worker.quitSafely();}
        if (old != null) {
            try { old.close(); } catch (SecurityException ignored) { }
        }
    }

    private void fail(String message) {
        screen.disconnect(message);
    }

    @Override public void onConnectionStateChange(BluetoothGatt g, int status, int state) {
        if(Looper.myLooper()!=Looper.getMainLooper()) {ui.post(()->onConnectionStateChange(g,status,state));return;}
        if (g != gatt) return;
        if (status != BluetoothGatt.GATT_SUCCESS || state == BluetoothProfile.STATE_DISCONNECTED) {
            fail("连接已断开 · GATT " + status);
        } else if (state == BluetoothProfile.STATE_CONNECTED) {
            screen.status("正在协商通信长度…");
            try {
                if (!g.requestMtu(517)) discover(g);
            } catch (SecurityException e) { fail("请检查蓝牙权限"); }
        }
    }

    @Override public void onMtuChanged(BluetoothGatt g, int mtu, int status) {
        if(Looper.myLooper()!=Looper.getMainLooper()) {ui.post(()->onMtuChanged(g,mtu,status));return;}
        if (g != gatt) return;
        if(status==BluetoothGatt.GATT_SUCCESS) this.mtu=mtu;
        screen.log("MTU " + mtu + " · GATT " + status);
        discover(g);
    }

    private void discover(BluetoothGatt g) {
        if (discovering) return;
        discovering = true;
        screen.status("正在读取蓝牙服务…");
        try {
            if (!g.discoverServices()) fail("无法读取服务");
        } catch (SecurityException e) { fail("请检查蓝牙权限"); }
    }

    @Override public void onServicesDiscovered(BluetoothGatt g, int status) {
        if(Looper.myLooper()!=Looper.getMainLooper()) {ui.post(()->onServicesDiscovered(g,status));return;}
        if (g != gatt) return;
        if (status != BluetoothGatt.GATT_SUCCESS) {
            fail("服务发现失败 · GATT " + status);
            return;
        }
        timer.removeCallbacksAndMessages(null);
        StringBuilder report = new StringBuilder("Name: ")
            .append(advertisedName == null ? "(unnamed)" : advertisedName).append('\n');
        int channels = 0;
        for (BluetoothGattService s : g.getServices()) {
            report.append("Service ").append(s.getUuid()).append('\n');
            // Keep standard GATT services in the report, off the CAN channel picker.
            boolean standard = s.getUuid().toString().matches("000018[0-9a-f]{2}-0000-1000-8000-00805f9b34fb");
            for (BluetoothGattCharacteristic c : s.getCharacteristics()) {
                int flags = c.getProperties();
                report.append("  ").append(c.getUuid()).append(" 0x")
                      .append(Integer.toHexString(flags));
                if ((flags & PROPERTY_WRITE) != 0) report.append(" Write");
                if ((flags & PROPERTY_WRITE_NO_RESPONSE) != 0) report.append(" WriteNoResponse");
                if ((flags & PROPERTY_NOTIFY) != 0) report.append(" Notify");
                if ((flags & PROPERTY_INDICATE) != 0) report.append(" Indicate");
                if (c.getDescriptor(Protocol.CCCD) != null) report.append(" CCCD");
                report.append('\n');
                if (!standard && (flags & (PROPERTY_NOTIFY | PROPERTY_INDICATE)) != 0 &&
                        c.getDescriptor(Protocol.CCCD) != null) {
                    screen.channel(++channels, c, () -> subscribe(c, false));
                }
            }
        }
        screen.report(report.toString());
        BluetoothGattService service = g.getService(Protocol.SERVICE);
        rx = service == null ? null : service.getCharacteristic(Protocol.RX);
        BluetoothGattCharacteristic boardTx = service == null ? null : service.getCharacteristic(Protocol.TX);
        boolean writable = rx != null && (rx.getProperties() &
                (PROPERTY_WRITE | PROPERTY_WRITE_NO_RESPONSE)) != 0;
        boolean subscribable = boardTx != null && boardTx.getDescriptor(Protocol.CCCD) != null
                && (boardTx.getProperties() & (PROPERTY_NOTIFY | PROPERTY_INDICATE)) != 0;
        Protocol.Mode mode = Protocol.mode(advertisedName, writable, subscribable);
        switch (mode) {
            case MISMATCH:
                fail(service == null ? "未找到指定的蓝牙服务" :
                    !writable ? "RX 缺失或不可写" : "TX 缺失或不可订阅");
                return;
            case PASSIVE:
                screen.log("RX 可写 · TX 支持" +
                    ((boardTx.getProperties() & PROPERTY_NOTIFY) != 0 ? "通知" : "指示"));
                subscribe(boardTx, false);
                return;
            case LEGACY_OPTION:
                screen.legacyOption(() -> subscribe(boardTx, true));
                break;
            case MANUAL:
                break;
        }
        screen.status(channels > 0 ? "已连接 · 请选择监听通道" : "无自定义通知通道，可复制清单");
    }

    private void subscribe(BluetoothGattCharacteristic channel, boolean useLegacy) {
        if (gatt == null || tx != null) return;
        BluetoothGatt g = gatt;
        tx = channel;
        legacy = useLegacy;
        screen.subscribing(tx, legacy);
        BluetoothGattDescriptor d = tx.getDescriptor(Protocol.CCCD);
        boolean notify = (tx.getProperties() & PROPERTY_NOTIFY) != 0;
        if (d == null || (!notify && (tx.getProperties() & PROPERTY_INDICATE) == 0)) {
            fail("读写特征不兼容，可复制服务清单");
            return;
        }
        byte[] enable = notify ? BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
                               : BluetoothGattDescriptor.ENABLE_INDICATION_VALUE;
        try {
            if (!g.setCharacteristicNotification(tx, true)) {
                fail("无法开启通知");
                return;
            }
            boolean started;
            if (Build.VERSION.SDK_INT >= 33) {
                started = g.writeDescriptor(d, enable) == BluetoothStatusCodes.SUCCESS;
            } else {
                d.setValue(enable);
                started = g.writeDescriptor(d);
            }
            if (!started) fail("无法订阅设备回传");
            else timeout("订阅回传超时", 5000);
        } catch (SecurityException e) { fail("请检查蓝牙权限"); }
    }

    @Override public void onDescriptorWrite(BluetoothGatt g, BluetoothGattDescriptor d, int status) {
        if(Looper.myLooper()!=Looper.getMainLooper()) {ui.post(()->onDescriptorWrite(g,d,status));return;}
        if (g != gatt || !Protocol.CCCD.equals(d.getUuid())) return;
        timer.removeCallbacksAndMessages(null);
        if (status != BluetoothGatt.GATT_SUCCESS) fail("订阅失败 · GATT " + status);
        else if (legacy) send(Query.HELLO);
        else if (Protocol.DEVICE.equals(advertisedName) && Protocol.TX.equals(tx.getUuid())) {
            upper = new Upper3();
            dispatch();
        }
        else screen.listening();
    }

    void refreshArm() {
        if (!usingCan && gatt != null && upper != null && !writing && upper.refresh()) dispatch();
    }

    void step(int axis, int direction) {
        if (!usingCan && gatt != null && upper != null && !writing &&
            upper.step(axis, direction, android.os.SystemClock.elapsedRealtime())) dispatch();
    }

    enum Action { READ, START, MOVE, DRAG, HOLD, EXIT }

    void action(Action action,double[] goal) {
        if(gatt==null || upper==null || !upper.verified || writing || upper.pending!=null) return;
        if(mtu<122) { screen.status("五轴需要 MTU 至少 122");return; }
        if(action==Action.MOVE && !upper.wristAllowed(goal)) {
            screen.status("目标超出腕部限位或缺少完整回包");return;
        }
        if(!usingCan) {
            if(action!=Action.READ && action!=Action.START) return;
            usingCan=true;
            if(action==Action.START) {
                try {gatt.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH);}
                catch(SecurityException e) {fail("请检查蓝牙权限");return;}
            }
        } else if(action==Action.READ || action==Action.START) return;
        bus.post(()->{
            if(gatt==null) return;
            try {
                switch(action) {
                    case READ: can.read(); break;
                    case START: can.start(now()); break;
                    case MOVE:
                        if(can.phase==CanSession.Phase.HOLD) {can.goal=goal.clone();can.move(now());}
                        break;
                    case DRAG: can.drag(); break;
                    case HOLD: can.hold(); break;
                    case EXIT: if(can.running()) can.exit(now()); break;
                }
                paintCan(true);
                if(action==Action.READ || action==Action.START) {
                    if(can.idle()) {usingCan=false;return;}
                    pump();
                }
            } catch(IllegalArgumentException e) {
                can.note=e.getMessage();paintCan(true);
            }
        });
    }

    private void paintCan(boolean force) {
        if(!force && painted==can.phase && now()-lastPaint<200) return;
        boolean changed=painted!=can.phase;
        lastPaint=now(); painted=can.phase;
        CanSession.Phase phase=can.phase;
        String note=can.note;
        double[] q=can.pose?can.q.clone():null;
        double[] tau=can.output==null?null:can.output.torque.clone();
        boolean start=can.canStart && upper.wristAllowed(q);
        String label=can.canStart && !start ? "腕部限位或回包不完整，请检查 MTU 并刷新" : note;
        int latency=can.worstMs;
        ui.post(()->{
            if(gatt==null) return;
            if(changed) screen.log("CAN · "+phase+" · "+label);
            screen.renderCan(phase,label,q,tau,start,latency);
        });
    }

    private final Runnable expired=()->busFailure("五轴应答超时");
    private void busFailure(String reason) {
        if(can.idle() && !usingCan) return;
        bus.removeCallbacks(expired);
        boolean risk=can.motionPossible();
        can.fault(reason);
        // No retransmission after faults. Stop the stream so that the board watchdog trips.
        String note=can.note;
        ui.post(()->{if(gatt!=null) fail((risk?"运动中断 · ":"")+note);});
    }

    private void pump() {
        BluetoothGatt g=gatt;
        if(g==null || !usingCan || can.idle()) return;
        try {
            byte[] payload=can.next(now()).getBytes(java.nio.charset.StandardCharsets.US_ASCII);
            sentCan=gotCan=false;
            int type=(rx.getProperties()&PROPERTY_WRITE_NO_RESPONSE)!=0 ? WRITE_TYPE_NO_RESPONSE : WRITE_TYPE_DEFAULT;
            boolean ok;
            if(Build.VERSION.SDK_INT>=33) ok=g.writeCharacteristic(rx,payload,type)==BluetoothStatusCodes.SUCCESS;
            else {rx.setWriteType(type);rx.setValue(payload);ok=g.writeCharacteristic(rx);}
            if(!ok) {busFailure("五轴写入失败");return;}
            bus.postDelayed(expired,can.timeout());
        } catch(IllegalArgumentException | SecurityException e) {busFailure(e.getMessage());}
    }

    private void advance() {
        if(!sentCan || !gotCan) return;
        bus.removeCallbacks(expired);
        if(can.idle()) {
            try {if(gatt!=null) gatt.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_BALANCED);}
            catch(SecurityException ignored) { }
        }
        paintCan(can.idle());
        if(can.idle()) usingCan=false;
        if(!can.idle()) bus.postDelayed(this::pump,can.delay(now()));
    }

    private void dispatch() {
        if (gatt == null || writing) return;
        timer.removeCallbacksAndMessages(null);
        upper.checkDeadline(android.os.SystemClock.elapsedRealtime());
        sent = upper.pending;
        screen.render(upper);
        if (sent == null) return;
        if (!Upper3.allowed(sent)) { fail("未识别的腕部指令"); return; }
        screen.log("→ " + sent);
        writing = true;
        write(sent.getBytes(java.nio.charset.StandardCharsets.US_ASCII), sent);
    }

    void send(Query query) {
        if (!legacy || !Protocol.LEGACY_DEVICE.equals(advertisedName) ||
                gatt == null || pending != null || (query != Query.HELLO && !verified)) return;
        pending = query;
        answered = false;
        writing = true;
        sample = new Protocol.Snapshot();
        screen.busy(query);
        write(query.bytes(), query.command);
    }

    private void write(byte[] payload, String name) {
        int type = (rx.getProperties() & PROPERTY_WRITE) != 0
            ? WRITE_TYPE_DEFAULT : WRITE_TYPE_NO_RESPONSE;
        try {
            boolean started;
            if (Build.VERSION.SDK_INT >= 33) {
                started = gatt.writeCharacteristic(rx, payload, type) == BluetoothStatusCodes.SUCCESS;
            } else {
                rx.setWriteType(type);
                rx.setValue(payload);
                started = gatt.writeCharacteristic(rx);
            }
            if (started) timeout(name + " 应答超时，请检查 MTU 和实机状态",
                    3000);
            else fail("发送失败，请重新连接");
        } catch (SecurityException e) { fail("请检查蓝牙权限"); }
    }

    @Override public void onCharacteristicWrite(BluetoothGatt g, BluetoothGattCharacteristic c, int status) {
        if (g != gatt || c != rx) return;
        if(Looper.myLooper()!=Looper.getMainLooper()) {
            if(usingCan) {
                if(status!=BluetoothGatt.GATT_SUCCESS) {busFailure("GATT 写失败");return;}
                sentCan=true; advance();
            } else ui.post(()->onCharacteristicWrite(g,c,status));
            return;
        }
        if (status != BluetoothGatt.GATT_SUCCESS) {
            fail("写入失败 · GATT " + status);
            return;
        }
        writing = false;
        if (upper != null) {
            if (!sent.equals(upper.pending)) dispatch();
            return;
        }
        finishIfReady();
    }

    @Override public void onCharacteristicChanged(BluetoothGatt g, BluetoothGattCharacteristic c) {
        onCharacteristicChanged(g, c, c.getValue());
    }

    @Override public void onCharacteristicChanged(BluetoothGatt g, BluetoothGattCharacteristic c, byte[] data) {
        if (g != gatt || c != tx || data == null) return;
        if(Looper.myLooper()!=Looper.getMainLooper()) {
            if(usingCan) {
                String msg=Upper3.body(new String(data,java.nio.charset.StandardCharsets.UTF_8));
                if(msg.startsWith("ERR") || msg.contains("Protection triggered") || msg.contains("CURRENT_SENSE_")) {
                    busFailure(msg);return;
                }
                if(!msg.startsWith("RX,")) return;
                try {can.receive(msg,now());gotCan=true;advance();}
                catch(IllegalArgumentException e) {busFailure(e.getMessage());}
            } else {
                byte[] copy=data.clone();
                ui.post(()->onCharacteristicChanged(g,c,copy));
            }
            return;
        }
        if (upper != null) {
            String packet = new String(data, java.nio.charset.StandardCharsets.UTF_8);
            screen.log("← " + Upper3.body(packet));
            if (writing && !sent.equals(upper.pending) && !packet.contains("Protection triggered")) return;
            if (upper.receive(packet, android.os.SystemClock.elapsedRealtime()) && !writing) dispatch();
        } else if (legacy) lines.accept(data, this::receive);
        else screen.notification(data);
    }

    private void receive(String line) {
        if (gatt == null) return;
        screen.log("← " + line);
        if (pending == null) return;
        if (line.startsWith("ERR") || line.contains("ERR,") || line.contains("No I'm")) {
            fail("设备拒绝指令，详见记录");
            return;
        }
        if (pending == Query.STATUS) answered |= sample.add(line);
        else answered |= pending.reply.matcher(line).find();
        finishIfReady();
    }

    // A notification can arrive before Android reports the write completion.
    private void finishIfReady() {
        if (writing || !answered || pending == null) return;
        timer.removeCallbacksAndMessages(null);
        Query done = pending;
        pending = null;
        if (done == Query.HELLO) {
            verified = true;
            send(Query.STATUS);
        } else {
            if (done == Query.STATUS) screen.sample(sample.a, sample.b);
            screen.ready();
        }
    }
}
