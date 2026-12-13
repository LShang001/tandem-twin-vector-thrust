/** @file LanService.java @module LinkHub/头显无线入口
 * @brief 由用户手动启动、可随时停止的前台服务。
 * @details 切换地址时断开上一条数据链路，离开任务不自动重启。 @frame N/A @units N/A */
package org.unignc.linkhub.ar;

import android.app.*;
import android.content.*;
import android.os.*;
import java.util.concurrent.*;

public final class LanService extends Service {
    static volatile String current;
    private Bridge running;
    private final ExecutorService worker=Executors.newSingleThreadExecutor();
    private final Handler main=new Handler(Looper.getMainLooper());
    private volatile int generation;
    @Override public IBinder onBind(Intent intent){return null;}
    @Override public int onStartCommand(Intent request,int flags,int id){
        if(request==null||"stop".equals(request.getAction())){stopSelf();return START_NOT_STICKY;}
        String host=request.getStringExtra("server");
        ResultReceiver reply=request.getParcelableExtra("result");
        NotificationManager nm=getSystemService(NotificationManager.class);
        nm.createNotificationChannel(new NotificationChannel("lan","无线遥测",NotificationManager.IMPORTANCE_LOW));
        PendingIntent stop=PendingIntent.getService(this,0,new Intent(this,LanService.class).setAction("stop"),PendingIntent.FLAG_IMMUTABLE);
        startForeground(1,new Notification.Builder(this,"lan").setContentTitle("LinkHub AR · 无线接收")
            .setSmallIcon(android.R.drawable.ic_dialog_info).setContentText(host).setOngoing(true)
            .addAction(new Notification.Action.Builder(null,"停止",stop).build()).build());
        generation=id;
        worker.execute(()->{
            try{
                Bridge.check(host);
                synchronized(this){
                    if(generation!=id)return;
                    if(!host.equals(current)){
                        closeBridge();running=new Bridge(host,name->getAssets().open("web/"+name));current=host;
                    }
                }
                reply.send(0,null);
            }catch(Exception e){
                if(generation!=id)return;
                Bundle info=new Bundle();
                info.putString("message",e instanceof java.net.BindException?"本机入口端口被占用，请关闭重复的接收器。":
                    "无法连接 "+host+"。确认电脑 LinkHub 已开启局域网访问，头显能用原地址打开页面。"+(current==null?"":" 当前仍连接 "+current));
                reply.send(1,info);
                main.post(()->{if(current==null)stopSelf(id);});
            }
        });
        return START_NOT_STICKY;
    }
    private synchronized void closeBridge(){if(running!=null)running.close();running=null;current=null;}
    @Override public void onTimeout(int id,int type){stopSelf();}
    @Override public void onDestroy(){generation=-1;worker.shutdownNow();closeBridge();super.onDestroy();}
}
