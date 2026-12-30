package com.coolrobo.arm;

/** Single-flight, feedback-paced five-axis controller. All times are elapsedRealtime ms.
 * Only the BLE adapter calls next() and receive(). No retries or autonomous restarts. */
final class CanSession {
    enum Phase { IDLE, READ, CONFIG, CHECK, ENABLE, HOLD, MOVE, DRAG, FADE, OFF }
    private static final int[] RID={10,9,21,22,23};
    Phase phase=Phase.IDLE;
    String note="请先读取五轴，确认全臂有支撑。";
    double[] q=new double[5], goal=new double[5];
    final double[] ranges={10,10,10,10,10};
    boolean pose, canStart, waiting;
    long sent, received, began, stable, lastDrive, started;
    int index, samples, worstMs;
    private double[] target, initial;
    private FiveControl policy;
    private FiveControl.Plan plan;
    FiveControl.Output output;
    private FiveControl.Output saved;

    boolean idle() { return phase==Phase.IDLE; }
    boolean running() { return phase==Phase.HOLD || phase==Phase.MOVE || phase==Phase.DRAG; }
    boolean motionPossible() {return running() || phase==Phase.ENABLE || phase==Phase.FADE || phase==Phase.OFF;}
    void read() {
        if(!idle()) return;
        phase=Phase.READ; pose=canStart=false; output=null;
        note="正在查询五轴";
    }
    void start(long now) {
        if(!idle() || !canStart || !pose) return;
        phase=Phase.CONFIG; index=samples=worstMs=0; started=now;
        canStart=false; initial=q.clone(); policy=new FiveControl();
        note="核对模式、量程和反馈周期";
    }
    void hold() {
        if(!running()) return;
        phase=Phase.HOLD; target=q.clone(); goal=q.clone(); note="按当前角度保持";
    }
    void drag() {
        if(phase!=Phase.HOLD) return;
        phase=Phase.DRAG; note="重力拖动 · 需支撑全臂";
    }
    void move(long now) {
        if(phase!=Phase.HOLD) return;
        if(now-received>=30 || stable<0 || now-stable<200 ||
           FiveControl.distance(q,target)>.03)
            throw new IllegalArgumentException("请等待机械臂稳定后重新确认");
        plan=new FiveControl.Plan(q,goal);
        phase=Phase.MOVE; began=now; note="执行五次插值";
    }
    void exit(long now) {
        if(phase==Phase.CONFIG || phase==Phase.CHECK) {
            phase=Phase.IDLE; note="已取消，请重新读取"; return;
        }
        if(!running()) return;
        if(output==null) { phase=Phase.OFF;return; }
        phase=Phase.FADE; began=now; saved=output; note="渐退中，继续支撑全臂并按住授权";
    }
    void fault(String why) {
        boolean on=motionPossible();
        phase=Phase.IDLE; waiting=pose=canStart=false; output=null;
        note=why+(on?" · 失能未确认，检查硬件":"");
    }
    int timeout() {
        // FC wakes and rechecks both local current sensors before remote enable.
        if(phase==Phase.ENABLE) return 180;
        return motionPossible() || phase==Phase.CHECK ? 30 : 600;
    }
    long delay(long now) {
        return running() || phase==Phase.FADE || phase==Phase.CHECK ?
            Math.max(0,10-(now-sent)):0;
    }
    String next(long now) {
        if(idle() || waiting) throw new IllegalStateException("请求重叠");
        if((running() || phase==Phase.FADE) &&
           (now-received>=30 || (lastDrive>=0 && now-lastDrive>25)))
            throw new IllegalArgumentException("控制周期超限");
        if((phase==Phase.CHECK || phase==Phase.ENABLE) && now-started>=2500)
            throw new IllegalArgumentException("启动检查超时");
        if(phase==Phase.ENABLE && now-received>25) throw new IllegalArgumentException("启用前反馈过期");
        String cmd;
        if(phase==Phase.CONFIG) cmd=CanFrames.query(RID[index]);
        else if(phase==Phase.CHECK || phase==Phase.READ) cmd=CanFrames.query(0);
        else if(phase==Phase.ENABLE) cmd=CanFrames.power(true);
        else if(phase==Phase.OFF || (phase==Phase.FADE && now-began>=2000)) {
            phase=Phase.OFF; cmd=CanFrames.power(false);
        } else {
            if(phase==Phase.FADE) output=saved.fade((now-began)*.001);
            else {
                if(phase==Phase.MOVE) {
                    double t=(now-began)*.001;
                    target=plan.at(t);
                    if(t>=plan.seconds && FiveControl.distance(q,target)<=.03) {
                        phase=Phase.HOLD; note="到达目标，保持中";
                    } else if(t>plan.seconds+3) { hold(); note="未到位，按实测位置保持"; }
                }
                output=policy.step(phase==Phase.DRAG,q,target,now);
            }
            lastDrive=now;
            cmd=CanFrames.drive(output,ranges);
        }
        waiting=true; sent=now;
        return cmd;
    }

    private void register(int[][] rows) {
        int r=RID[index];
        for(int i=0;i<rows.length;i++) {
            int[] d=rows[i];
            int u=d[4]|(d[5]<<8)|(d[6]<<16)|(d[7]<<24);
            float v=Float.intBitsToFloat(u);
            if(d[0]!=i+1 || d[1]!=0 || d[2]!=0x33 || d[3]!=r ||
                !(r==10?u==1:r==9?u!=0:r==21?v==12.5f:r==22?v==30:v==10 || (i>=3 && v==.5f)))
                throw new IllegalArgumentException("J"+(i+1)+" 配置不匹配");
            if(r==23) ranges[i]=v;
        }
        if(++index==RID.length) phase=Phase.CHECK;
    }

    void receive(String msg,long now) {
        if(!waiting || now<sent || now-sent>=timeout()) throw new IllegalArgumentException("反馈过期");
        int[][] rows=CanFrames.decode(msg,phase==Phase.CONFIG && RID[index]==9?3:5);
        waiting=false; received=now;
        if(phase==Phase.CONFIG) {register(rows);return;}
        double[] sample=new double[5];
        boolean stationary=true, disabled=true;
        for(int i=0;i<5;i++) {
            int[] d=rows[i];
            int state=d[0]>>4;
            if(state!=0) disabled=false;
            if((state==0 && d[1]==0 && (d[2]==0x33 || d[2]==0x55)) ||
               state>1 || (phase!=Phase.READ && state!=(phase==Phase.CHECK || phase==Phase.OFF?0:1))
               || d[6]>=60 || d[7]>=60)
                throw new IllegalArgumentException("J"+(i+1)+" 状态或温度异常");
            sample[i]=FiveAxisFeedback.joint(i+1,(d[1]*256+d[2])*25.0/65535-12.5);
            double v=Math.abs((d[3]*16+(d[4]>>4))*60.0/4095-30);
            if(v>1.5) throw new IllegalArgumentException("关节速度超限");
            if(v>.06) stationary=false;
        }
        if(!FiveControl.valid(sample)) throw new IllegalArgumentException("反馈角度超限");
        pose=true; q=sample;
        if(!stationary) stable=-1;
        else if(stable<0) stable=now;
        if(phase==Phase.READ || phase==Phase.OFF) {
            canStart=phase==Phase.READ && disabled && stationary;
            note=phase==Phase.OFF?"五轴失能反馈已确认":canStart?"五轴已失能，等待启动确认":"已读取，启动要求五轴静止且失能";
            phase=Phase.IDLE; goal=q.clone(); output=null;
        } else if(phase==Phase.CHECK || phase==Phase.ENABLE) {
            if(!stationary || FiveControl.distance(q,initial)>.03)
                throw new IllegalArgumentException("启动姿态变化或未静止");
            if(phase==Phase.CHECK) {
                worstMs=Math.max(worstMs,(int)(now-sent));
                if(worstMs>25) throw new IllegalArgumentException("蓝牙往返超过 25 ms");
                if(++samples==12) phase=Phase.ENABLE;
            } else {
                phase=Phase.HOLD; stable=now; lastDrive=-1; hold();
            }
        }
    }
}
