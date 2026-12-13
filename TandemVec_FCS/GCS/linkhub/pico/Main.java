/** @file Main.java @module LinkHub/头显无线入口
 * @brief 接收用户输入的电脑地址并在系统浏览器打开头显本机页面。
 * @details 仅连接手动指定的局域网地址，不扫描设备。 @frame N/A @units 端口号 */
package org.unignc.linkhub.ar;

import android.app.*;
import android.content.*;
import android.graphics.*;
import android.net.Uri;
import android.os.*;
import android.text.InputType;
import android.view.*;
import android.widget.*;

public final class Main extends Activity {
    private LinearLayout stack;
    private TextView message;
    private EditText input;
    private Button open;
    private int dp(int n) { return Math.round(n*getResources().getDisplayMetrics().density); }
    private void add(View view) {
        LinearLayout.LayoutParams lp=new LinearLayout.LayoutParams(-1,-2);
        lp.bottomMargin=dp(12);
        stack.addView(view,lp);
    }
    private TextView label(String str,int size,int color) {
        TextView v=new TextView(this); v.setText(str); v.setTextSize(size); v.setTextColor(color); add(v); return v;
    }
    private Button button(String str,int bg,int fg) {
        Button b=new Button(this); b.setText(str); b.setAllCaps(false); b.setTextSize(18);
        b.setTextColor(fg); b.setBackgroundColor(bg); b.setMinHeight(dp(56)); add(b); return b;
    }
    @Override public void onCreate(Bundle state) {
        super.onCreate(state);
        int cyan=0xff70f3e2,dark=0xff081922;
        ScrollView scroll=new ScrollView(this); scroll.setBackgroundColor(dark);
        stack=new LinearLayout(this);stack.setOrientation(LinearLayout.VERTICAL);
        stack.setPadding(dp(30),dp(38),dp(30),dp(32));scroll.addView(stack); setContentView(scroll);
        label("LINKHUB   /   WIRELESS AR",16,cyan);
        label("连接电脑上的 LinkHub",27,Color.WHITE);
        label("输入头显能打开的电脑地址，保留端口。可粘贴完整的 HTTP 网址。",16,0xffb3cad9);
        input=new EditText(this);input.setSingleLine();input.setTextSize(21);input.setTextColor(Color.WHITE);
        input.setInputType(InputType.TYPE_CLASS_TEXT|InputType.TYPE_TEXT_VARIATION_URI);
        input.setHint("192.168.1.10:8093");input.setText(getPreferences(0).getString("server",""));add(input);
        open=button("连接并打开 PICO 浏览器",cyan,dark);
        Button stop=button("停止无线接收",0xff213c4a,Color.WHITE);
        message=label("",16,cyan);
        label("数据通过当前局域网明文传输，请使用可信 Wi-Fi。仅在接收时运行，关闭任务或点击停止即可退出。",15,0xffa6c4d2);
        open.setOnClickListener(v->connect());
        stop.setOnClickListener(v->{stopService(new Intent(this,LanService.class));message.setText("已停止接收");open.setEnabled(true);});
    }
    @Override protected void onResume(){
        super.onResume();
        if(LanService.current!=null)message.setText("当前电脑  "+LanService.current+"\n浏览器入口  "+Bridge.URL);
    }
    private void connect(){
        final String host;
        try { host=Bridge.endpoint(input.getText().toString()); }
        catch(Exception err){message.setText("请输入电脑的局域网 IPv4 地址和端口，例如 192.168.1.10:8093");return;}
        getPreferences(0).edit().putString("server",host).apply();input.setText(host);
        open.setEnabled(false);message.setText("正在检查 "+host);
        ResultReceiver reply=new ResultReceiver(new Handler(getMainLooper())) {
            @Override protected void onReceiveResult(int code,Bundle info){
                if(isFinishing()||isDestroyed())return;
                open.setEnabled(true);
                if(code!=0){message.setText(info.getString("message"));return;}
                message.setText("已连接 "+host+"\n在 PICO 浏览器打开 "+Bridge.URL);
                if(!hasWindowFocus())return;
                Intent go=new Intent(Intent.ACTION_VIEW,Uri.parse(Bridge.URL));
                try { startActivity(go.setPackage("com.picoxr.browser")); }
                catch(ActivityNotFoundException ex){
                    try{startActivity(go.setPackage(null));}catch(ActivityNotFoundException absent){message.setText("请用支持 WebXR 的浏览器打开 "+Bridge.URL);}
                }
            }
        };
        startForegroundService(new Intent(this,LanService.class).putExtra("server",host).putExtra("result",reply));
    }
}
