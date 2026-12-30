package com.coolrobo.arm;

/** Upper3 CAN worksheet. One ATT value = 1..5 complete ASCII lines. */
final class CanFrames {
    private static final String HEX="0123456789ABCDEF";

    private static void append(StringBuilder b, int id, byte[] d) {
        if (b.length()!=0) b.append('\n');
        b.append("TX,").append(HEX.charAt(id>>8)).append(HEX.charAt(id>>4&15))
            .append(HEX.charAt(id&15)).append(',');
        for(byte v:d) b.append(HEX.charAt(v>>4&15)).append(HEX.charAt(v&15));
    }

    static String query(int rid) {
        StringBuilder b=new StringBuilder(119);
        for(int i=1;i<=(rid==9?3:5);i++)
            append(b,2047,new byte[]{(byte)i,0,(byte)(rid==0?0xcc:0x33),(byte)rid,0,0,0,0});
        return b.toString();
    }

    static String power(boolean on) {
        StringBuilder b=new StringBuilder(119);
        for(int i=1;i<=5;i++) append(b,i,new byte[]{-1,-1,-1,-1,-1,-1,-1,(byte)(on?0xfc:0xfd)});
        return b.toString();
    }

    private static int code(double v,double lo,double hi,int max) {
        if (!(v>=lo && v<=hi)) throw new IllegalArgumentException("MIT 量程错误");
        return (int)((v-lo)*max/(hi-lo));
    }

    static String drive(FiveControl.Output o,double[] ranges) {
        StringBuilder b=new StringBuilder(119);
        for(int i=0;i<5;i++) {
            int p=code(o.position[i],-12.5,12.5,65535);
            int kp=code(o.kp[i],0,500,4095), kd=code(o.kd[i],0,5,4095);
            double r=ranges[i];
            int t=code(o.torque[i],-r,r,4095);
            if(i>=3) {
                // Round to nearest, then clamp to the closest code INSIDE the wrist limit.
                int lo=(int)Math.ceil((r-(i==3?.14:.03))*4095/(2*r));
                t=Math.max(lo,Math.min(4095-lo,(int)Math.round((o.torque[i]+r)*4095/(2*r))));
            }
            append(b,i+1,new byte[]{(byte)(p>>8),(byte)p,127,(byte)(0xf0|(kp>>8)),
                (byte)kp,(byte)(kd>>4),(byte)((kd<<4)|(t>>8)),(byte)t});
        }
        return b.toString();
    }

    static int[][] decode(String packet,int count) {
        if(packet.length()!=24*count-1) throw new IllegalArgumentException("反馈长度错误");
        int[][] data=new int[count][8];
        for(int i=0;i<count;i++) {
            int k=i*24;
            if((i!=0 && packet.charAt(k-1)!='\n') || !packet.startsWith("RX,01",k) ||
               packet.charAt(k+5)!='1'+i || packet.charAt(k+6)!=',')
                throw new IllegalArgumentException("反馈顺序错误");
            for(int j=0;j<8;j++) {
                int a=HEX.indexOf(packet.charAt(k+7+j*2)),b=HEX.indexOf(packet.charAt(k+8+j*2));
                if(a<0 || b<0) throw new IllegalArgumentException("反馈格式错误");
                data[i][j]=a*16+b;
            }
            if((data[i][0]&15)!=i+1) throw new IllegalArgumentException("反馈节点错误");
        }
        return data;
    }
}
