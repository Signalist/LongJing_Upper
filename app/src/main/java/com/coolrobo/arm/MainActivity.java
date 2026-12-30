// BLE discovery and control for the five-axis arm. Author: Codex
package com.coolrobo.arm;

import android.Manifest;
import android.annotation.SuppressLint;
import android.app.Activity;
import android.bluetooth.*;
import android.bluetooth.le.*;
import android.content.*;
import android.content.pm.PackageManager;
import android.graphics.Typeface;
import android.graphics.drawable.*;
import android.os.*;
import android.view.*;
import android.widget.*;

import java.text.SimpleDateFormat;
import java.util.*;

import static com.coolrobo.arm.Protocol.Query;

@SuppressLint("MissingPermission")
public final class MainActivity extends Activity {
    private static final int NAVY = 0xff15283d, MUTED = 0xff52667a, WHITE = 0xffffffff,
        ORANGE = 0xffff944d, PALE = 0xffe6ecf2, PAPER = 0xfff2f5f8;
    private final Handler timer = new Handler(Looper.getMainLooper());
    private final Map<String, Button> devices = new HashMap<>();
    private final String[] permissions = Build.VERSION.SDK_INT >= 31
        ? new String[] { Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT }
        : new String[] { Manifest.permission.ACCESS_FINE_LOCATION };
    private BluetoothLeScanner scanner;
    private ScanCallback scan;
    private BoardLink link;
    private LinearLayout results, fivePanel, wristPanel;
    private FiveAxisFeedback feedback = new FiveAxisFeedback();
    private final TextView[] angles = new TextView[6];
    private TextView summary;
    private static final String WAITING = "连接后读取位置。点动前需单独确认。";
    private Button readArm;
    private TextView badge, details;
    private final Button[][] jogButtons = new Button[6][2];
    private Button action, refresh, fault, limits, copy;
    private TextView message, subtitle, posA, posB, stamp, history;
    private String services = "";
    private final StringBuilder records = new StringBuilder();

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        ScrollView scroll = new ScrollView(this);
        scroll.setBackgroundColor(PAPER);
        scroll.setFillViewport(true);
        if (Build.VERSION.SDK_INT >= 35) {
            scroll.setOnApplyWindowInsetsListener((v, insets) -> {
                android.graphics.Insets i = insets.getInsets(WindowInsets.Type.systemBars() |
                        WindowInsets.Type.displayCutout());
                v.setPadding(i.left, i.top, i.right, i.bottom);
                return insets;
            });
            getWindow().getDecorView().getWindowInsetsController().setSystemBarsAppearance(
                WindowInsetsController.APPEARANCE_LIGHT_STATUS_BARS,
                WindowInsetsController.APPEARANCE_LIGHT_STATUS_BARS);
        }
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(dp(20), dp(22), dp(20), dp(30));
        scroll.addView(root);
        LinearLayout brand = row(root, 0);
        ImageView icon = new ImageView(this);
        icon.setImageResource(R.drawable.arm);
        brand.addView(icon, dp(42), dp(42));
        TextView title = text(brand, "机械臂助手", 23, NAVY, true, 0);
        title.setPadding(dp(12), 0, 0, 0);
        weight(title);
        badge = text(brand, "未连接", 14, MUTED, true, 0);

        LinearLayout board = card(root, NAVY, 22);
        subtitle = text(board, Protocol.DEVICE + "   /   BLE", 14, 0xffbed2e5, false, 0);
        message = text(board, "尚未连接控制板", 20, WHITE, true, 6);
        message.setAccessibilityLiveRegion(View.ACCESSIBILITY_LIVE_REGION_POLITE);
        action = button(board, "扫描控制板", ORANGE, 18, v -> {
            if (link != null) disconnect("已断开连接");
            else if (scan != null) stopScan("已停止扫描");
            else startScan();
        });
        results = column(root, 0);
        fivePanel = card(root, WHITE, 16);
        LinearLayout header = row(fivePanel, 0);
        weight(text(header, "关节角度  /  rad", 18, NAVY, true, 0));
        readArm = button(header, "刷新位置", PALE, 0, v -> {
            if (link != null) link.refreshArm();
        });
        readArm.setEnabled(false);
        summary = text(fivePanel, WAITING, 14, MUTED, false, 6);
        for (int i = 1; i <= 5; i++) {
            LinearLayout r = row(fivePanel, 12);
            text(r, "J" + i + "   ", 16, NAVY, true, 0);
            angles[i] = text(r, "—", 17, NAVY, true, 0);
            angles[i].setTypeface(Typeface.MONOSPACE, Typeface.BOLD);
            weight(angles[i]);
            final int axis = i;
            for (int j=0; j<2; j++) {
                final int dir = j == 0 ? -1 : 1;
                Button b = button(r, dir < 0 ? "−" : "+", PALE, 0, v -> confirmStep(axis,dir));
                b.setTextSize(21);
                b.setContentDescription("J" + i + (dir < 0 ? " 减少" : " 增加") + "零点五度");
                b.setEnabled(false);
                b.setAlpha(.45f);
                LinearLayout.LayoutParams p = (LinearLayout.LayoutParams)b.getLayoutParams();
                p.width = dp(48);
                p.leftMargin = dp(6);
                jogButtons[i][j] = b;
            }
        }
        details = text(fivePanel, "单次点动 0.5°。断开蓝牙不能急停。", 14, MUTED, false, 16);
        buildCan(root);
        buildFive(root);
        LinearLayout panel = wristPanel = card(root, WHITE, 16);
        panel.setVisibility(View.GONE);
        text(panel, "旧版腕部位置", 18, NAVY, true, 0);
        stamp = text(panel, "等待 UpperFOC 回传 · 原始角度，单位 rad", 14, MUTED, false, 4);
        LinearLayout axes = row(panel, 16);
        posA = axis(axes, "A 轴");
        posB = axis(axes, "B 轴");
        LinearLayout queries = row(panel, 16);
        refresh = query(queries, "读位置", Query.STATUS, 0);
        limits = query(queries, "查限位", Query.LIMITS, 8);
        fault = query(queries, "查故障", Query.FAULT, 8);
        text(panel, "旧版文本查询仅适用于 UpperFOC 腕板。", 14, MUTED, false, 14);
        LinearLayout heading = row(root, 18);
        weight(text(heading, "通信记录", 18, NAVY, true, 0));
        copy = button(heading, "复制诊断信息", PALE, 0, v -> {
            getSystemService(ClipboardManager.class).setPrimaryClip(
                ClipData.newPlainText("BLE", services + "\n" + records + feedback.report()));
            Toast.makeText(this, "已复制服务清单和通信记录", Toast.LENGTH_SHORT).show();
        });
        copy.setEnabled(false);
        copy.setAlpha(0.6f);
        history = text(root, "暂无连接记录", 14, MUTED, false, 10);
        history.setTextIsSelectable(true);
        history.setTypeface(Typeface.MONOSPACE);
        setQueries(false);
        setContentView(scroll);
    }

    private boolean allowed() {
        for (String p : permissions)
            if (checkSelfPermission(p) != PackageManager.PERMISSION_GRANTED) return false;
        return true;
    }

    @Override public void onRequestPermissionsResult(int id, String[] names, int[] grants) {
        super.onRequestPermissionsResult(id, names, grants);
        if (id != 1) return;
        if (allowed()) startScan();
        else status(Build.VERSION.SDK_INT >= 31 ? "请在设置中允许访问附近设备" : "蓝牙扫描需要定位权限");
    }

    private void startScan() {
        if (!allowed()) {
            requestPermissions(permissions, 1);
            return;
        }
        results.removeAllViews();
        devices.clear();
        BluetoothAdapter bt = getSystemService(BluetoothManager.class).getAdapter();
        try {
            if (bt == null || !bt.isEnabled() || (scanner = bt.getBluetoothLeScanner()) == null) {
                status("请先开启手机蓝牙");
                return;
            }
            scan = new ScanCallback() {
                @Override public void onScanResult(int type, ScanResult result) {
                    if (scan != this || !allowed()) return;
                    BluetoothDevice device = result.getDevice();
                    String address = device.getAddress();
                    ScanRecord ad = result.getScanRecord();
                    String raw = ad == null ? null : ad.getDeviceName();
                    String name = raw == null ? "" : raw.trim();
                    boolean knownService = ad != null && ad.getServiceUuids() != null
                        && ad.getServiceUuids().contains(new ParcelUuid(Protocol.SERVICE));
                    boolean exact = Protocol.DEVICE.equals(name);
                    if (!exact && !knownService && !Protocol.LEGACY_DEVICE.equals(name)) return;
                    Button previous = devices.get(address);
                    if (previous != null) {
                        if (!exact || Protocol.DEVICE.equals(previous.getTag())) return;
                        results.removeView(previous);
                    }
                    String label = name.isEmpty() ? "UpperFOC 服务（未广播名称）" : name;
                    Button item = button(results, label + "  ·  " + result.getRssi() + " dBm\n" + address,
                        exact ? ORANGE : WHITE, 8, v -> connect(device, label, name));
                    item.setTag(name);
                    devices.put(address, item);
                    if (exact) {
                        results.removeView(item);
                        results.addView(item, 0);
                    }
                }
                @Override public void onScanFailed(int code) {
                    if (scan == this) stopScan("扫描失败 · " + code + "，请稍后重试");
                }
            };
            status("扫描中，请选择控制板");
            action.setText("停止扫描");
            scanner.startScan(null, new ScanSettings.Builder()
                .setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).build(), scan);
            timer.postDelayed(() -> stopScan(devices.isEmpty()
                ? (Build.VERSION.SDK_INT <= 30 ? "未发现设备，请检查定位开关和控制板" : "未发现设备，请检查控制板广播")
                : "请选择需要连接的控制板"), 10000);
        } catch (SecurityException | IllegalStateException e) {
            stopScan("请检查蓝牙开关和权限");
        }
    }

    private void stopScan(String note) {
        timer.removeCallbacksAndMessages(null);
        ScanCallback old = scan;
        scan = null;
        if (old != null) {
            try { scanner.stopScan(old); } catch (SecurityException | IllegalStateException ignored) { }
        }
        action.setText("重新扫描");
        status(note);
    }

    private void connect(BluetoothDevice device, String label, String advertisedName) {
        stopScan("正在连接…");
        results.removeAllViews();
        devices.clear();
        records.setLength(0);
        feedback = new FiveAxisFeedback();
        services = "";
        copy.setEnabled(false);
        copy.setAlpha(0.6f);
        history.setText("等待设备响应…");
        subtitle.setText(label);
        action.setText("断开连接");
        link = new BoardLink(this, advertisedName);
        try { link.connect(device); }
        catch (SecurityException | IllegalStateException e) { disconnect("请检查蓝牙开关和权限"); }
    }

    void disconnect(String note) {
        if (link != null) link.close();
        link = null;
        getWindow().clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        for(Button b:new Button[]{liveMove,liveDrag,liveHold,liveExit}) b.setEnabled(false);
        for(Button b:liveGoals) b.setEnabled(false);
        livePanel.setVisibility(View.GONE);
        livePhase=CanSession.Phase.IDLE;
        livePose=null;
        liveStart.setEnabled(false);
        liveRead.setEnabled(true);
        liveNote.setText("点击读取，使用 CAN 报文表的 TX/RX。");
        for(int i=0;i<5;i++) { liveValues[i].setText("J"+(i+1)+"   —");liveGoals[i].setText("—"); }
        timer.removeCallbacksAndMessages(null);
        results.removeAllViews();
        action.setEnabled(true);
        action.setAlpha(1f);
        fivePanel.setVisibility(View.VISIBLE);
        wristPanel.setVisibility(View.GONE);
        summary.setText(WAITING);
        badge.setText("未连接");
        readArm.setEnabled(false);
        details.setText("单次点动 0.5°。断开蓝牙不能急停。");
        for (int i=1; i<=5; i++) setJog(i,false);
        for (int i = 1; i <= 5; i++) angles[i].setText("—");
        setQueries(false);
        subtitle.setText(Protocol.DEVICE + "   /   BLE");
        action.setText("重新扫描");
        posA.setText("—");
        posB.setText("—");
        stamp.setText("等待 UpperFOC 回传 · 原始角度，单位 rad");
        status(note);
        log(note);
    }

    @Override protected void onStop() {
        if (playing) { stopPreview(); previewNote.setText("预览已暂停，保留模拟姿态。"); }
        if (scan != null) stopScan("已停止扫描");
        if (link != null) disconnect("离开应用，已断开");
        super.onStop();
    }

    void status(String note) { message.setText(note); }

    void report(String data) {
        services = data;
        log("已读取蓝牙服务，可复制查看 UUID");
    }

    void channel(int index, BluetoothGattCharacteristic c, Runnable subscribe) {
        String label = "监听通道 " + index + "\n" + c.getUuid();
        button(results, label, WHITE, 8, v -> subscribe.run());
    }

    void legacyOption(Runnable subscribe) {
        BoardLink current = link;
        button(results, "旧版 UpperFOC 文本查询", PALE, 8, v ->
            new android.app.AlertDialog.Builder(this)
                .setTitle("仅适用于旧版腕板")
                .setMessage("会发送 HELLO 5090 和 STAT?。使用 10.24 五轴 CAN 时请选择监听通道。")
                .setNegativeButton("取消", null)
                .setPositiveButton("确认旧版协议", (d, w) -> {
                    if (link == current) subscribe.run();
                }).show());
    }

    void subscribing(BluetoothGattCharacteristic c, boolean legacy) {
        results.removeAllViews();
        if (legacy) {
            fivePanel.setVisibility(View.GONE);
            wristPanel.setVisibility(View.VISIBLE);
        }
        status("正在订阅蓝牙通知…");
        log("服务 " + c.getService().getUuid() + "\n通道 " + c.getUuid());
    }

    void notification(byte[] data) {
        feedback.accept(data, SystemClock.elapsedRealtime());
        if (feedback.packets <= 3) log("TX  " + Protocol.preview(data));
    }

    void listening() {
        badge.setText("只读监听");
        status("已连接 · 只读监听");
        log("已订阅，复制诊断信息可查看首批原始数据");
        updateFeedback();
    }

    private void setJog(int axis, boolean enabled) {
        for (Button b : jogButtons[axis]) {
            b.setEnabled(enabled);
            b.setAlpha(enabled ? 1f : .45f);
        }
    }

    private LinearLayout livePanel;
    private TextView liveNote;
    private Button liveRead, liveStart, liveMove, liveHold, liveDrag, liveExit;
    private final TextView[] liveValues=new TextView[5];
    private final Button[] liveGoals=new Button[5];
    private final double[] liveTarget=new double[5];
    private double[] livePose;
    private CanSession.Phase livePhase=CanSession.Phase.IDLE;

    private void buildCan(LinearLayout root) {
        livePanel=card(root,WHITE,16);
        livePanel.setVisibility(View.GONE);
        text(livePanel,"五轴实机  /  CAN",18,NAVY,true,0);
        text(livePanel,"需支持 TX/RX 转发的固件。使用机械支撑和独立急停，失能后可能掉臂。",14,0xff91341e,false,6);
        liveNote=text(livePanel,"点击读取，使用 CAN 报文表的 TX/RX。",14,MUTED,false,8);
        liveRead=button(livePanel,"读取五轴",PALE,8,v->{
            if(link!=null) link.action(BoardLink.Action.READ,null);
        });
        text(livePanel,"实测 rad  ·  前馈指令 N·m  ·  目标 rad",13,MUTED,false,10);
        for(int i=0;i<5;i++) {
            final int n=i;
            LinearLayout r=row(livePanel,5);
            liveValues[i]=text(r,"J"+(i+1)+"   —",13,NAVY,false,0);
            liveValues[i].setTypeface(Typeface.MONOSPACE);
            weight(liveValues[i]);
            liveGoals[i]=button(r,"—",0xffe4f4f0,0,v->editLive(n));
            ((LinearLayout.LayoutParams)liveGoals[i].getLayoutParams()).width=dp(92);
            liveGoals[i].setEnabled(false);
        }
        liveStart=button(livePanel,"检查并启动五轴保持",ORANGE,10,v->confirmCan(BoardLink.Action.START));
        liveMove=button(livePanel,"确认五轴目标",ORANGE,8,v->confirmCan(BoardLink.Action.MOVE));
        LinearLayout r=row(livePanel,6);
        liveDrag=button(r,"重力拖动",PALE,0,v->confirmCan(BoardLink.Action.DRAG));
        liveHold=button(r,"停止并保持",PALE,0,v->{if(link!=null)link.action(BoardLink.Action.HOLD,null);});
        weight(liveDrag);weight(liveHold);
        liveExit=button(livePanel,"渐退失能  ·  2 秒",0xffffdfd9,8,v->confirmCan(BoardLink.Action.EXIT));
        for(Button b:new Button[]{liveStart,liveMove,liveDrag,liveHold,liveExit}) b.setEnabled(false);
    }

    private void editLive(int n) {
        BoardLink current=link;
        if(current==null || livePhase!=CanSession.Phase.HOLD) return;
        EditText field=new EditText(this);
        field.setInputType(android.text.InputType.TYPE_CLASS_NUMBER |
            android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL | android.text.InputType.TYPE_NUMBER_FLAG_SIGNED);
        field.setText(Double.toString(liveTarget[n])); field.selectAll();
        new android.app.AlertDialog.Builder(this).setTitle("J"+(n+1)+" 实机目标 / rad")
            .setView(field).setItems(new String[]{"目标 +0.5°","目标 −0.5°"},(d,k)->{
                if(link==current) changeLive(n,liveTarget[n]+(k==0?1:-1)*Math.PI/360);
            }).setNegativeButton("取消",null).setPositiveButton("仅更新目标",(d,w)->{
                if(link!=current) return;
                try {changeLive(n,Double.parseDouble(field.getText().toString().replace(',','.')));}
                catch(NumberFormatException e){Toast.makeText(this,"输入无效",Toast.LENGTH_SHORT).show();}
            }).show();
    }

    private void changeLive(int n,double value) {
        if(livePhase!=CanSession.Phase.HOLD || livePose==null) return;
        double[] draft=liveTarget.clone(); draft[n]=value;
        try {
            new FiveControl.Plan(livePose,draft);
            liveTarget[n]=value;
            liveGoals[n].setText(String.format(Locale.ROOT,"%.4f",value));
        } catch(IllegalArgumentException e) {Toast.makeText(this,e.getMessage(),Toast.LENGTH_SHORT).show();}
    }

    private void confirmCan(BoardLink.Action action) {
        BoardLink current=link;
        if(current==null) return;
        double[] draft=liveTarget.clone();
        String message;
        switch(action) {
            case START: message="仅限实板授权输入已核实的专用构建。停止其他主控，确认五轴标定、限位和掉线保护。按住授权按键再确认，检查通过后将使能五轴。"; break;
            case MOVE:
                message="五轴绝对目标 / rad";
                for(int i=0;i<5;i++) message+=String.format(Locale.ROOT,"\nJ%d   %+.4f",i+1,draft[i]);
                break;
            case DRAG: message="进入低刚度拖动。请托住全臂。";break;
            default: message="请托稳机械臂，继续按住授权并等待五轴失能确认。";break;
        }
        new android.app.AlertDialog.Builder(this).setTitle("确认实机操作")
            .setMessage(message+"\n\n蓝牙中断或超时可能失去支撑，断连不能急停。")
            .setNegativeButton("取消",null).setPositiveButton("确认",(d,w)->{
                if(link==current) current.action(action,draft);
            }).show();
    }

    void renderCan(CanSession.Phase phase,String note,double[] q,double[] tau,boolean start,int latency) {
        boolean idle=phase==CanSession.Phase.IDLE, hold=phase==CanSession.Phase.HOLD;
        boolean running=hold || phase==CanSession.Phase.DRAG || phase==CanSession.Phase.MOVE;
        if(q!=null && (idle || (hold && phase!=livePhase))) System.arraycopy(q,0,liveTarget,0,5);
        livePose=q; livePhase=phase;
        liveNote.setText(note+(latency>0?" · 启动采样最大往返 "+latency+" ms":""));
        liveRead.setEnabled(idle); liveStart.setEnabled(idle && start);
        liveMove.setEnabled(hold); liveDrag.setEnabled(hold);
        liveHold.setEnabled(running && !hold); liveExit.setEnabled(running);
        readArm.setEnabled(idle);
        if(!idle) {
            getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
            for(int i=1;i<=5;i++) setJog(i,false);
            status("CAN · "+note);
        } else {
            getWindow().clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
            status(note);
        }
        for(int i=0;i<5;i++) {
            String value=q==null?"—":String.format(Locale.ROOT,"%+.4f",q[i]);
            String ff=tau==null?"—":String.format(Locale.ROOT,"%+.4f",tau[i]);
            liveValues[i].setText("J"+(i+1)+" "+value+"  "+ff);
            liveGoals[i].setText(q==null?"—":String.format(Locale.ROOT,"%.4f",liveTarget[i]));
            liveGoals[i].setEnabled(hold);
        }
    }

    // Offline calculations have their own clock and no BoardLink.
    private final Handler previewClock = new Handler(Looper.getMainLooper());
    private final double[] goal = new double[5];
    private double[] pose = new double[5];
    private final Button[] targets = new Button[5];
    private final TextView[] samples = new TextView[5];
    private TextView previewNote;
    private CheckBox dragPreview;
    private Button play;
    private boolean playing;

    private void buildFive(LinearLayout root) {
        LinearLayout panel=card(root, WHITE, 16);
        text(panel,"五轴计算  /  离线预览",18,NAVY,true,0);
        text(panel,"只在手机计算，不向电机发送。默认从零姿态开始，可导入只读监听的五轴快照。",14,MUTED,false,6);
        text(panel,"模拟角度 rad  ·  电机前馈 N·m  ·  目标 rad",12,MUTED,false,10);
        for(int i=0;i<5;i++) {
            int n=i;
            LinearLayout r=row(panel,6);
            samples[i]=text(r,"",13,NAVY,false,0);
            samples[i].setTypeface(Typeface.MONOSPACE);
            weight(samples[i]);
            targets[i]=button(r,"",0xffe4f4f0,0,v->editGoal(n));
            targets[i].setContentDescription("编辑 J"+(n+1)+" 目标角度");
            ((LinearLayout.LayoutParams)targets[i].getLayoutParams()).width=dp(96);
        }
        dragPreview=new CheckBox(this);
        dragPreview.setText("用拖动模式计算增益和前馈");
        attach(panel,dragPreview,8);
        previewNote=text(panel,"点击绿色数字修改目标角度。",14,MUTED,false,6);
        play=button(panel,"预览轨迹",PALE,10,v->{
            if (playing) { stopPreview(); previewNote.setText("预览已停止，保留当前模拟姿态。"); }
            else startPreview();
        });
        LinearLayout controls=row(panel,6);
        weight(button(controls,"归零预览",PALE,0,v->resetPreview(new double[5],"模拟姿态已归零")));
        weight(button(controls,"导入监听快照",PALE,0,v->{
            double[] q=feedback.snapshot(SystemClock.elapsedRealtime());
            if(link==null || q==null) {
                Toast.makeText(this,"没有 1 秒内的完整五轴监听数据",Toast.LENGTH_SHORT).show();
                return;
            }
            resetPreview(q,"已导入监听快照，仅供离线计算");
        }));
        renderPreview(new double[5]);
    }

    private void resetPreview(double[] q,String note) {
        stopPreview();
        pose=q;
        System.arraycopy(q,0,goal,0,5);
        renderPreview(new double[5]);
        previewNote.setText(note);
    }

    private void editGoal(int n) {
        EditText input=new EditText(this);
        input.setInputType(android.text.InputType.TYPE_CLASS_NUMBER |
            android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL | android.text.InputType.TYPE_NUMBER_FLAG_SIGNED);
        input.setText(Double.toString(goal[n]));
        input.selectAll();
        new android.app.AlertDialog.Builder(this).setTitle("J"+(n+1)+" 模拟目标 / rad")
            .setView(input).setNegativeButton("取消",null)
            .setPositiveButton("更新目标",(d,w)->{
                try {
                    double[] next=goal.clone();
                    next[n]=Double.parseDouble(input.getText().toString().replace(',','.'));
                    FiveControl.Plan plan=new FiveControl.Plan(pose,next);
                    goal[n]=next[n];
                    targets[n].setText(String.format(Locale.ROOT,"%.4f",goal[n]));
                    previewNote.setText(String.format(Locale.ROOT,"规划时长 %.2f 秒",plan.seconds));
                } catch (IllegalArgumentException e) {
                    Toast.makeText(this,"角度无效、超限或轨迹过长",Toast.LENGTH_SHORT).show();
                }
            }).show();
    }

    private void renderPreview(double[] torque) {
        for(int i=0;i<5;i++) {
            samples[i].setText(String.format(Locale.ROOT,"J%d %+.4f  %+.4f",i+1,pose[i],torque[i]));
            targets[i].setText(String.format(Locale.ROOT,"%.4f",goal[i]));
        }
    }

    private void stopPreview() {
        previewClock.removeCallbacksAndMessages(null);
        playing=false;
        play.setText("预览轨迹");
        dragPreview.setEnabled(true);
        for(Button b:targets) b.setEnabled(true);
    }

    private void startPreview() {
        final FiveControl.Plan plan=new FiveControl.Plan(pose,goal);
        final FiveControl policy=new FiveControl();
        final boolean drag=dragPreview.isChecked();
        final int end=(int)Math.ceil(plan.seconds*100)*10;
        playing=true;
        play.setText("停止预览");
        dragPreview.setEnabled(false);
        for(Button b:targets) b.setEnabled(false);
        // Ideal tracking only. Four 10 ms model steps per UI refresh.
        previewClock.post(new Runnable() {
            int ms;
            FiveControl.Output saved;
            public void run() {
                FiveControl.Output out=null;
                try {
                    for(int i=0;i<4 && ms<=end+2000;i++,ms+=10) {
                        if(ms<=end) {
                            pose=plan.at(ms/1000.0);
                            out=saved=policy.step(drag,pose,pose,ms);
                        } else out=saved.fade((ms-end)/1000.0);
                    }
                } catch(IllegalArgumentException e) {
                    stopPreview(); previewNote.setText(e.getMessage()); return;
                }
                renderPreview(out.torque);
                if(ms>end+2000) {
                    stopPreview(); previewNote.setText("预览完成，模拟前馈已渐退至零。");
                } else {
                    previewNote.setText(ms>end ? "模拟渐退 2 秒" :
                        String.format(Locale.ROOT,"理想跟踪  %.2f / %.2f 秒",(ms-10)/1000.0,plan.seconds));
                    previewClock.postDelayed(this,40);
                }
            }
        });
    }

    void render(Upper3 model) {
        boolean idle = model.pending == null;
        if(model.verified) livePanel.setVisibility(View.VISIBLE);
        liveRead.setEnabled(idle && model.verified);
        liveStart.setEnabled(false);
        badge.setText(model.verified ? "腕部 CMD" : "握手中");
        status(idle ? "已连接 · 腕部点动 0.5°" : model.note);
        readArm.setEnabled(idle && model.verified);
        summary.setText(idle ? time() + "  " + model.note : model.note);
        details.setText("此处仅点动 J4、J5，五轴控制见下方。断开蓝牙不能急停。");
        for (int i=1; i<=5; i++) {
            angles[i].setText(model.display[i]);
            setJog(i, idle && model.eligible[i]);
        }
    }

    private void confirmStep(int axis, int dir) {
        BoardLink current = link;
        if (current == null || axis<4 || axis>5) return;
        String warning = "腕板会保持新目标，蓝牙断开后仍可能运动。原版固件默认关闭故障脚和母线电压自动保护。";
        new android.app.AlertDialog.Builder(this)
            .setTitle("J" + axis + (dir > 0 ? "  +0.5°" : "  −0.5°"))
            .setMessage(warning + "\n\n请确认已停止其他控制程序，机械臂有支撑、运动范围无人且硬件急停可用。")
            .setNegativeButton("取消", null)
            .setPositiveButton("确认单步", (d, w) -> {
                if (current == link) current.step(axis, dir);
            }).show();
    }

    private void updateFeedback() {
        long now = SystemClock.elapsedRealtime();
        summary.setText(feedback.packets == 0 ? "已订阅 TX，等待设备主动回传…" :
            "收到 " + feedback.packets + " 条通知，匹配 " + feedback.matches + " 帧");
        for (int i = 1; i <= 5; i++) angles[i].setText(feedback.display(i, now));
        timer.postDelayed(this::updateFeedback, 250);
    }

    void busy(Query query) {
        setQueries(false);
        status(query == Query.HELLO ? "正在验证 UpperFOC…" : "正在查询 " + query.command);
        log("→ " + query.command);
    }

    void ready() {
        badge.setText("旧版只读");
        setQueries(true);
        status("已连接 · 只读");
    }

    private void setQueries(boolean enabled) {
        for (Button b : new Button[]{refresh, limits, fault}) {
            b.setEnabled(enabled);
            b.setAlpha(enabled ? 1f : 0.60f);
        }
    }

    private String time() { return new SimpleDateFormat("HH:mm:ss", Locale.ROOT).format(new Date()); }

    void sample(double a, double b) {
        posA.setText(String.format(Locale.ROOT, "%.4f", a));
        posB.setText(String.format(Locale.ROOT, "%.4f", b));
        stamp.setText(time() + "  读取 · 原始角度，单位 rad");
    }

    void log(String line) {
        records.append(time()).append("  ").append(line).append('\n');
        if (records.length() > 8192) records.delete(0, records.indexOf("\n", records.length() - 8192) + 1);
        history.setText(records.toString());
        copy.setEnabled(true);
        copy.setAlpha(1f);
    }

    private int dp(int units) { return Math.round(units * getResources().getDisplayMetrics().density); }

    private void attach(LinearLayout parent, View child, int top) {
        LinearLayout.LayoutParams p = new LinearLayout.LayoutParams(
            parent.getOrientation() == LinearLayout.HORIZONTAL ? -2 : -1, -2);
        p.topMargin = dp(top);
        parent.addView(child, p);
    }

    private void weight(View child) {
        LinearLayout.LayoutParams p = (LinearLayout.LayoutParams) child.getLayoutParams();
        p.width = 0;
        p.weight = 1;
    }

    private LinearLayout column(LinearLayout parent, int top) {
        LinearLayout box = new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL);
        attach(parent, box, top);
        return box;
    }

    private LinearLayout row(LinearLayout parent, int top) {
        LinearLayout box = column(parent, top);
        box.setOrientation(LinearLayout.HORIZONTAL);
        box.setGravity(Gravity.CENTER_VERTICAL);
        return box;
    }

    private GradientDrawable shape(int color, int radius) {
        GradientDrawable bg = new GradientDrawable();
        bg.setColor(color);
        bg.setCornerRadius(dp(radius));
        return bg;
    }

    private LinearLayout card(LinearLayout parent, int color, int top) {
        LinearLayout box = column(parent, top);
        box.setPadding(dp(18), dp(18), dp(18), dp(18));
        box.setBackground(shape(color, 18));
        return box;
    }

    private TextView text(LinearLayout parent, String label, int size, int color, boolean bold, int top) {
        TextView v = new TextView(this);
        v.setText(label);
        v.setTextColor(color);
        v.setTextSize(size);
        if (bold) v.setTypeface(Typeface.DEFAULT_BOLD);
        attach(parent, v, top);
        return v;
    }

    private TextView axis(LinearLayout parent, String name) {
        LinearLayout col = column(parent, 0);
        weight(col);
        text(col, name, 15, MUTED, true, 0);
        TextView v = text(col, "—", 24, NAVY, true, 2);
        v.setTypeface(Typeface.MONOSPACE, Typeface.BOLD);
        v.setAutoSizeTextTypeUniformWithConfiguration(13, 24, 1, android.util.TypedValue.COMPLEX_UNIT_SP);
        v.setMaxLines(1);
        return v;
    }

    private Button button(LinearLayout parent, String label, int color, int top, View.OnClickListener listener) {
        Button b = new Button(this);
        b.setStateListAnimator(null);
        b.setBackground(new RippleDrawable(android.content.res.ColorStateList.valueOf(0x2515283d),
                shape(color, 12), null));
        b.setTextColor(NAVY);
        b.setTextSize(15);
        b.setAllCaps(false);
        b.setText(label);
        b.setMinWidth(0);
        b.setMinimumWidth(0);
        b.setMinHeight(dp(48));
        b.setPadding(dp(8), dp(6), dp(8), dp(6));
        b.setOnClickListener(listener);
        attach(parent, b, top);
        return b;
    }

    private Button query(LinearLayout parent, String label, Query q, int gap) {
        Button b = button(parent, label, PALE, 0, v -> { if (link != null) link.send(q); });
        weight(b);
        ((LinearLayout.LayoutParams) b.getLayoutParams()).leftMargin = dp(gap);
        return b;
    }
}
