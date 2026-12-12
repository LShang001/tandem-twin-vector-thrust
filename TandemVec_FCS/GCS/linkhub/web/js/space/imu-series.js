/** @file imu-series.js @module LinkHub/实时空间卡片
 * @brief IMU 双卡共用一条原始采样请求。 @details 按时间戳只追加新值，换源时取消旧请求。
 * @frame 保持原始遥测轴序 @units 秒、度每秒、米每二次方秒 */
export const channels={
  gyro:['gyro_x_dps','gyro_y_dps','gyro_z_dps'],
  acc:['acc_x_ms2','acc_y_ms2','acc_z_ms2']
};
const keys=Object.values(channels).flat();
const buffers=Object.fromEntries(keys.map(key=>[key,[]]));
let active=null, pending=null, next=0;

export function clearImu(){
  pending?.abort();pending=null;active=null;next=0;
  for(const key of keys)buffers[key].length=0;
}

async function pull(now,request){
  const timer=setTimeout(()=>request.abort(),2400);
  try{
    const since=Math.min(...keys.map(k=>buffers[k].at(-1)?.t??now-3));
    const url=`/api/analysis/series?channels=${keys.join(',')}&n=1800&since=${Math.max(now-3.2,since-.002).toFixed(3)}`;
    const res=await fetch(url,{signal:request.signal,cache:'no-store'});
    if(!res.ok)return;
    const data=await res.json();
    if(pending!==request||request.signal.aborted||!data.ok)return;
    for(const key of keys){
      const arr=buffers[key],raw=data.series?.[key];
      if(!Array.isArray(raw))continue;
      for(const pair of raw){
        if(!Array.isArray(pair))continue;
        const [t,v]=pair;
        if(Number.isFinite(t)&&Number.isFinite(v)&&t>(arr.at(-1)?.t??-Infinity)&&t<=now+1)arr.push({t,v});
      }
      let cut=Math.max(0,arr.length-2000);
      while(cut<arr.length&&arr[cut].t<now-3.3)cut++;
      if(cut)arr.splice(0,cut);
    }
  }catch{ /* 读取失败时保留快照读数，旧波形按真实时间移出。 */ }
  finally{clearTimeout(timer);if(pending===request)pending=null;}
}

export function imuSeries(source,now,enabled){
  if(active!==source||!enabled){if(active!==null)clearImu();}
  if(enabled&&source&&Number.isFinite(now)){
    active=source;
    if(!pending&&performance.now()>=next){
      next=performance.now()+250;
      pending=new AbortController();
      void pull(now,pending);
    }
  }
  return buffers;
}
