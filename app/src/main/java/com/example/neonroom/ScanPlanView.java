package com.example.neonroom;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.DashPathEffect;
import android.graphics.Paint;
import android.view.View;
import org.json.JSONArray;
import org.json.JSONObject;

/** Read-only local plan preview, in the persisted anchor's meter coordinates. */
public final class ScanPlanView extends View {
    private final Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private JSONObject plan;
    private float[] head;
    private static final int WALL = Color.rgb(95,218,195);
    private static final int GRID = Color.rgb(42,55,65);
    public ScanPlanView(Context context) { super(context); setBackgroundColor(Color.rgb(17,25,34)); }
    public void update(JSONObject value,float[] lastPosition) { plan=value;head=lastPosition;invalidate(); }
    private float dp(float n){return n*getResources().getDisplayMetrics().density;}
    private void color(int c,float width){paint.setColor(c);paint.setStrokeWidth(width);paint.setStyle(Paint.Style.STROKE);paint.setPathEffect(null);paint.setStrokeCap(Paint.Cap.ROUND);}
    private void label(Canvas c,String text,float x,float y,int tint,float sp) {
        paint.setStyle(Paint.Style.FILL);paint.setColor(tint);paint.setTextSize(dp(sp));paint.setPathEffect(null);
        c.drawText(text,x,y,paint);
    }
    @Override protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        JSONArray walls=plan==null?null:plan.optJSONArray("walls");
        JSONArray openings=plan==null?null:plan.optJSONArray("openings");
        if(walls==null||walls.length()==0){
            label(canvas,"No measured wall candidates yet",dp(20),getHeight()/2f,Color.LTGRAY,15);
            return;
        }
        float minX=Float.MAX_VALUE,maxX=-Float.MAX_VALUE,minZ=Float.MAX_VALUE,maxZ=-Float.MAX_VALUE;
        for(int i=0;i<walls.length();i++){
            JSONObject w=walls.optJSONObject(i);if(w==null)continue;
            for(String k:new String[]{"a","b"}){
                JSONArray p=w.optJSONArray(k);if(p==null||p.length()<2)continue;
                float x=(float)p.optDouble(0),z=(float)p.optDouble(1);
                if(!Float.isFinite(x)||!Float.isFinite(z))continue;
                minX=Math.min(minX,x);maxX=Math.max(maxX,x);minZ=Math.min(minZ,z);maxZ=Math.max(maxZ,z);
            }
        }
        if(minX>maxX||minZ>maxZ)return;
        float pad=dp(32),w=Math.max(1,maxX-minX),h=Math.max(1,maxZ-minZ);
        float scale=Math.max(.1f,Math.min((getWidth()-2*pad)/w,(getHeight()-2*pad)/h));
        float ox=(getWidth()-(maxX-minX)*scale)/2-minX*scale;
        float oz=(getHeight()-(maxZ-minZ)*scale)/2-minZ*scale;
        // Meter grid (or coarser if the room is large).
        float step=1;
        while(scale*step<dp(22))step*=2;
        color(GRID,dp(1));
        for(float x=(float)Math.ceil(minX/step)*step;x<=maxX;x+=step)canvas.drawLine(ox+x*scale,pad,ox+x*scale,getHeight()-pad,paint);
        for(float z=(float)Math.ceil(minZ/step)*step;z<=maxZ;z+=step)canvas.drawLine(pad,oz+z*scale,getWidth()-pad,oz+z*scale,paint);
        for(int i=0;i<walls.length();i++)drawSegment(canvas,walls.optJSONObject(i),ox,oz,scale,WALL,false);
        if(openings!=null)for(int i=0;i<openings.length();i++){
            JSONObject o=openings.optJSONObject(i);if(o==null)continue;
            drawSegment(canvas,o,ox,oz,scale,o.optString("type").startsWith("door")?Color.rgb(255,189,90):Color.rgb(112,176,255),true);
        }
        if(head!=null&&head.length>=3&&Float.isFinite(head[0])&&Float.isFinite(head[2])){
            float x=ox+head[0]*scale,y=oz+head[2]*scale;
            if(x>0&&x<getWidth()&&y>0&&y<getHeight()){
                paint.setPathEffect(null);paint.setStyle(Paint.Style.FILL);paint.setColor(Color.WHITE);
                canvas.drawCircle(x,y,dp(4),paint);
                label(canvas,"Last headset position",x+dp(7),y-dp(7),Color.WHITE,10);
            }
        }
        color(Color.GRAY,dp(1));
        float bar=scale*step;canvas.drawLine(dp(14),getHeight()-dp(13),dp(14)+bar,getHeight()-dp(13),paint);
        label(canvas,String.format(java.util.Locale.US,"%.0f m",step),dp(14),getHeight()-dp(19),Color.LTGRAY,10);
        label(canvas,"X →  Z ↓   •   anchor coordinates",dp(12),dp(18),Color.LTGRAY,10);
    }
    private void drawSegment(Canvas canvas,JSONObject item,float ox,float oz,float scale,int tint,boolean dashed) {
        if(item==null)return;JSONArray a=item.optJSONArray("a"),b=item.optJSONArray("b");
        if(a==null||b==null||a.length()<2||b.length()<2)return;
        float x1=(float)a.optDouble(0),z1=(float)a.optDouble(1),x2=(float)b.optDouble(0),z2=(float)b.optDouble(1);
        if(!Float.isFinite(x1)||!Float.isFinite(z1)||!Float.isFinite(x2)||!Float.isFinite(z2))return;
        color(tint,dp(dashed?4:3));
        if(dashed)paint.setPathEffect(new DashPathEffect(new float[]{dp(6),dp(4)},0));
        canvas.drawLine(ox+x1*scale,oz+z1*scale,ox+x2*scale,oz+z2*scale,paint);
        float length=(float)Math.hypot(x2-x1,z2-z1);
        if(dashed||length*scale>dp(65)) label(canvas,
            (dashed?item.optString("type")+" ":"")+String.format(java.util.Locale.US,"%.2f m",length),
            ox+(x1+x2)*scale/2+dp(4),oz+(z1+z2)*scale/2-dp(5),tint,10);
    }
}
