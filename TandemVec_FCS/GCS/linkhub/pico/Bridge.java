/** @file Bridge.java @module LinkHub/头显无线入口
 * @brief 在头显回环地址提供随包页面与只读遥测。
 * @details 固定上游路径，浏览器脚本仅来自 APK。只转发实时快照、模块清单与 IMU 采样。
 * @frame N/A @units 超时毫秒、大小字节 */
package org.unignc.linkhub.ar;

import java.io.*;
import java.net.*;
import java.nio.charset.StandardCharsets;
import java.util.*;
import java.util.concurrent.*;

final class Bridge implements Closeable {
    static final int PORT=17643;
    static final String LOCAL="localhost:"+PORT, URL="http://"+LOCAL+"/ar.html";
    interface Assets { InputStream open(String name) throws IOException; }
    private final String host;
    private final Assets assets;
    private final ServerSocket listener=new ServerSocket();
    private final Set<Socket> sockets=ConcurrentHashMap.newKeySet();
    private final ExecutorService pool=new ThreadPoolExecutor(0,16,15,TimeUnit.SECONDS,new SynchronousQueue<>());

    static String endpoint(String text) throws IOException {
        String address=text.trim();
        boolean full=address.startsWith("http://");
        URI uri=URI.create(full?address:"http://"+address);
        String ip=uri.getHost();
        int port=uri.getPort()<0?(full?80:8093):uri.getPort();
        if(uri.getUserInfo()!=null||ip==null||!ip.matches("[0-9]{1,3}(\\.[0-9]{1,3}){3}")||port<1||port>65535)
            throw new IOException("地址无效");
        InetAddress target=InetAddress.getByName(ip);
        if(!target.isSiteLocalAddress())throw new IOException("请使用局域网地址");
        return target.getHostAddress()+":"+port;
    }

    Bridge(String server,Assets assets) throws IOException {
        this.host=endpoint(server);this.assets=assets;
        listener.setReuseAddress(true);
        listener.bind(new InetSocketAddress("127.0.0.1",PORT));
        new Thread(()->{
            while(!listener.isClosed()){
                try{
                    Socket client=listener.accept();sockets.add(client);
                    try{pool.execute(()->serve(client));}
                    catch(RejectedExecutionException busy){sockets.remove(client);client.close();}
                }catch(IOException closed){break;}
            }
        },"LinkHub-local").start();
    }
    @Override public void close(){
        try{listener.close();}catch(IOException ignored){}
        pool.shutdownNow();
        for(Socket s:sockets)try{s.close();}catch(IOException ignored){}
    }
    private static void write(OutputStream out,String text) throws IOException {out.write(text.getBytes(StandardCharsets.US_ASCII));}
    private static byte[] read(InputStream in,int max) throws IOException {
        ByteArrayOutputStream bytes=new ByteArrayOutputStream();byte[] buf=new byte[8192];int n;
        while((n=in.read(buf))!=-1){
            if(bytes.size()+n>max)throw new IOException("响应过大");
            bytes.write(buf,0,n);
        }
        return bytes.toByteArray();
    }
    private static byte[] json(String host,String resource) throws IOException {
        HttpURLConnection link=(HttpURLConnection)new java.net.URL("http://"+host+resource).openConnection(Proxy.NO_PROXY);
        link.setInstanceFollowRedirects(false);link.setConnectTimeout(3000);link.setReadTimeout(3500);link.setUseCaches(false);
        try{
            if(link.getResponseCode()!=200||link.getContentType()==null||!link.getContentType().startsWith("application/json"))throw new IOException("上游不可用");
            try(InputStream in=link.getInputStream()){return read(in,1024*1024);}
        }finally{link.disconnect();}
    }
    static void check(String host) throws IOException {
        String modules=new String(json(endpoint(host),"/api/modules"),StandardCharsets.UTF_8);
        if(!modules.contains("\"enabled\"")||!modules.contains("\"relay\""))throw new IOException("未找到 LinkHub");
    }
    private static String headers(InputStream in) throws IOException {
        StringBuilder bytes=new StringBuilder();int suffix=0;
        while(bytes.length()<16384){
            int b=in.read();if(b<0)throw new EOFException();bytes.append((char)b);
            suffix=(suffix<<8)|b;if(suffix==0x0d0a0d0a)return bytes.toString();
        }
        throw new IOException("请求头过长");
    }
    private static void reply(OutputStream out,String status,String type,byte[] body) throws IOException {
        write(out,"HTTP/1.1 "+status+"\r\nContent-Type: "+type+"; charset=utf-8\r\nContent-Length: "+body.length+
            "\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\n"+
            "Content-Security-Policy: default-src 'self'; style-src 'self' 'unsafe-inline'; connect-src 'self' ws://"+LOCAL+"; img-src 'self' data: blob:; object-src 'none'; frame-ancestors 'none'; base-uri 'none'\r\n\r\n");
        out.write(body);
    }
    private void serve(Socket client){
        try(Socket remote=client){
            client.setSoTimeout(5000);client.setTcpNoDelay(true);
            OutputStream out=client.getOutputStream();
            String[] lines=headers(new BufferedInputStream(client.getInputStream())).split("\r\n");
            Map<String,String> fields=new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
            for(int i=1;i<lines.length;i++){
                int k=lines[i].indexOf(':');if(k>0)fields.put(lines[i].substring(0,k),lines[i].substring(k+1).trim());
            }
            String[] parts=lines[0].split(" ");
            if(parts.length!=3||!parts[0].equals("GET")||!LOCAL.equals(fields.get("Host"))||
                (fields.containsKey("Origin")&&!("http://"+LOCAL).equals(fields.get("Origin")))){
                reply(out,"403 Forbidden","text/plain",new byte[0]);return;
            }
            String path=parts[1];
            if(path.equals("/ws")&&("http://"+LOCAL).equals(fields.get("Origin"))&&"websocket".equalsIgnoreCase(fields.get("Upgrade"))){
                stream(client,fields.get("Sec-WebSocket-Key"));return;
            }
            if(path.equals("/api/modules")||path.matches("/api/analysis/series\\?channels=[a-z0-9_,]{1,160}&n=1800&since=[0-9.]{1,24}")){
                byte[] body;
                try{body=json(host,path);}catch(IOException e){reply(out,"503 Unavailable","application/json","{}".getBytes());return;}
                reply(out,"200 OK","application/json",body);return;
            }
            String name=path.split("\\?",2)[0];
            if(name.equals("/"))name="/ar.html";
            if(name.matches("/(ar\\.html|js/([a-z0-9_-]+/)*[a-z0-9_-]+\\.js|css/ar\\.css)")){
                try(InputStream data=assets.open(name.substring(1))){
                    reply(out,"200 OK",name.endsWith(".js")?"text/javascript":name.endsWith(".css")?"text/css":"text/html",read(data,1024*1024));return;
                }catch(FileNotFoundException missing){ /* 仅发布打包进来的静态文件。 */ }
            }
            reply(out,"404 Not Found","text/plain",new byte[0]);
        }catch(IOException ignored){ /* 页面关闭或网络切换后，由工作台自动重连。 */ }
        finally{sockets.remove(client);}
    }

    // 独立建立固定 /ws 订阅，不转发浏览器请求正文、凭证或写入操作。
    // 上游 WebSocket 不协商压缩。只接收文本流，在本地回答上游心跳。
    private void stream(Socket client,String key) throws IOException {
        if(key==null||!key.matches("[A-Za-z0-9+/]{22}=="))return;
        Socket upstream=new Socket();sockets.add(upstream);
        try(Socket server=upstream){
            URI target=URI.create("http://"+host);
            server.connect(new InetSocketAddress(target.getHost(),target.getPort()),3500);
            server.setTcpNoDelay(true);server.setSoTimeout(6500);
            OutputStream toServer=server.getOutputStream(),out=client.getOutputStream();
            write(toServer,"GET /ws HTTP/1.1\r\nHost: "+host+"\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Key: "+key+"\r\n\r\n");
            DataInputStream in=new DataInputStream(new BufferedInputStream(server.getInputStream()));
            String response=headers(in);
            if(!response.startsWith("HTTP/1.1 101 "))return;
            String accept=null;
            for(String line:response.split("\r\n"))if(line.toLowerCase(Locale.ROOT).startsWith("sec-websocket-accept:"))accept=line.substring(21).trim();
            if(accept==null||!accept.matches("[A-Za-z0-9+/]{27}="))return;
            write(out,"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: "+accept+"\r\n\r\n");
            java.security.SecureRandom random=new java.security.SecureRandom();
            while(!listener.isClosed()){
                int a=in.readUnsignedByte(),b=in.readUnsignedByte(),op=a&15;
                if((a&112)!=0||b>=128||op==8)return;
                long n=b==127?in.readLong():b==126?in.readUnsignedShort():b;
                if(n<0||n>2097152)return;
                byte[] data=new byte[(int)n];in.readFully(data);
                if(op==9&&n<=125){
                    byte[] mask=new byte[4];random.nextBytes(mask);
                    for(int i=0;i<data.length;i++)data[i]^=mask[i%4];
                    toServer.write(138);toServer.write(128|data.length);toServer.write(mask);toServer.write(data);
                }else if(op==1||op==0){
                    ByteArrayOutputStream buffer=new ByteArrayOutputStream(data.length+10);
                    DataOutputStream frame=new DataOutputStream(buffer);
                    frame.writeByte(a);frame.writeByte(b);if(b==126)frame.writeShort((int)n);if(b==127)frame.writeLong(n);
                    frame.write(data);buffer.writeTo(out);
                }
            }
        }finally{sockets.remove(upstream);}
    }
}
