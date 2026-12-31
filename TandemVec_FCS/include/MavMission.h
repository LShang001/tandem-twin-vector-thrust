/**
 * @file MavMission.h
 * @module 固件/任务协议
 * @brief MAVLink 2 航点传输服务和带授权的 LinkHub 控制通道
 * @details 支持 MISSION_INT、双向传输、丢包重试及来源隔离。完成传输不会启动飞行。
 * @frame WGS84 经纬度，NED 垂直取反，GLOBAL_RELATIVE_ALT 高度相对起飞点
 * @units degE7、m、s、ms
 * @ref PROTOCOL-001 附 MAVLink Mission Protocol 对照
 * @see https://mavlink.io/en/messages/common.html
 */
#pragma once
#include "MissionArchive.h"
namespace mission {
// 本地实验类型，仅承载 UniGNC 的控制租约，标准航点交换不依赖该扩展。
constexpr uint16_t kControlPayload=0xC731;
struct MavService {
  using Send=void (*)(const mavlink_message_t &);
  using Item=mavlink_mission_item_int_t;
  Item banks[2][kLimit]{};
  uint8_t bank=0, count=0, expected=0, received=0, sys=0, comp=0, retries=0;
  uint32_t last=0, version=0, completed=0;
  uint8_t ownerSys=0,ownerComp=0;
  uint32_t ownerTicket=0;
  bool peer(const mavlink_message_t &src) const {return sys==src.sysid && comp==src.compid;}
  static bool destination(uint8_t s,uint8_t c){return s==1 && (c==1 || !c);}
  void ack(Send send,uint8_t s,uint8_t c,uint8_t result,uint8_t type=0) {
    mavlink_message_t r;
    mavlink_msg_mission_ack_pack(1,1,&r,s,c,result,type,result==MAV_MISSION_ACCEPTED?version:0);
    send(r);
  }
  void request(Send send,uint32_t now){
    mavlink_message_t r;last=now;
    mavlink_msg_mission_request_int_pack(1,1,&r,sys,comp,received,0);send(r);
  }
  void tick(Send send,uint32_t now,bool writable){
    if (!expected) return;
    if (!writable || (now-last>=250 && retries>=5)) {
      expected=0;ack(send,sys,comp,MAV_MISSION_OPERATION_CANCELLED);return;
    }
    if (now-last>=250){++retries;request(send,now);}
  }
  static uint8_t validate(const Item &v){
    if (v.command!=MAV_CMD_NAV_WAYPOINT) return MAV_MISSION_UNSUPPORTED;
    if (v.frame!=MAV_FRAME_GLOBAL_RELATIVE_ALT && v.frame!=MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)
      return MAV_MISSION_UNSUPPORTED_FRAME;
    if (v.x < -900000000 || v.x > 900000000) return MAV_MISSION_INVALID_PARAM5_X;
    if (v.y < -1800000000 || v.y > 1800000000) return MAV_MISSION_INVALID_PARAM6_Y;
    if (!(v.z>=-1000 && v.z<=1000)) return MAV_MISSION_INVALID_PARAM7;
    if (!(v.param1>=0 && v.param1<=20)) return MAV_MISSION_INVALID_PARAM1;
    if (!(v.param2>=0 && v.param2<=1000)) return MAV_MISSION_INVALID_PARAM2;
    if (!std::isfinite(v.param3)) return MAV_MISSION_INVALID_PARAM3;
    if (!std::isnan(v.param4) && !(v.param4>=0 && v.param4<=360)) return MAV_MISSION_INVALID_PARAM4;
    return MAV_MISSION_ACCEPTED;
  }
  bool handle(const mavlink_message_t &src,Send send,uint32_t now,bool writable) {
    mavlink_message_t reply;
    const uint8_t s=src.sysid,c=src.compid;
    switch (src.msgid) {
    case MAVLINK_MSG_ID_TUNNEL: {
      mavlink_tunnel_t v;
      mavlink_msg_tunnel_decode(&src,&v);
      // 只消费任务载荷，其他 TUNNEL 留给各自的协议处理器。
      if (v.payload_type!=kControlPayload) return false;
      if (v.target_system!=1 || v.target_component!=1 ||
          v.payload_length>128 || v.payload_length<16 || s==0 || c==0) return true;
      auto &ctl=controller();
      if (v.payload[1]!=Query && ctl.ticket && ctl.ticket==ownerTicket && (s!=ownerSys || c!=ownerComp)) return true;
      uint8_t result[128]{};
      const uint8_t bytes=exchange(ctl,now,v.payload,v.payload_length,result);
      if (bytes) {
        if (v.payload[1]!=Query && result[2]==Ok){ownerTicket=ctl.ticket;ownerSys=s;ownerComp=c;}
        mavlink_msg_tunnel_pack(1,1,&reply,s,c,kControlPayload,bytes,result);send(reply);
      }
      return true;
    }
    case MAVLINK_MSG_ID_MISSION_REQUEST_LIST: {
      mavlink_mission_request_list_t v; mavlink_msg_mission_request_list_decode(&src,&v);
      if(!destination(v.target_system,v.target_component)) return true;
      if(v.mission_type) ack(send,s,c,MAV_MISSION_UNSUPPORTED,v.mission_type);
      else {mavlink_msg_mission_count_pack(1,1,&reply,s,c,count,0,version);send(reply);}
      return true;
    }
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
    case MAVLINK_MSG_ID_MISSION_REQUEST: {
      // 两种请求的线格式相同，按现行任务规范统一答复 ITEM_INT。
      mavlink_mission_request_int_t v;mavlink_msg_mission_request_int_decode(&src,&v);
      if(!destination(v.target_system,v.target_component)) return true;
      if(v.mission_type || v.seq>=count){ack(send,s,c,v.mission_type?MAV_MISSION_UNSUPPORTED:MAV_MISSION_INVALID_SEQUENCE,v.mission_type);return true;}
      Item item=banks[bank][v.seq];item.target_system=s;item.target_component=c;
      mavlink_msg_mission_item_int_encode(1,1,&reply,&item);send(reply);return true;
    }
    case MAVLINK_MSG_ID_MISSION_CLEAR_ALL:
    case MAVLINK_MSG_ID_MISSION_COUNT: {
      uint16_t size=0;uint8_t type=0;
      if (src.msgid==MAVLINK_MSG_ID_MISSION_COUNT){
        mavlink_mission_count_t v;mavlink_msg_mission_count_decode(&src,&v);
        if(!destination(v.target_system,v.target_component))return true;
        size=v.count;type=v.mission_type;
      }else{
        mavlink_mission_clear_all_t v;mavlink_msg_mission_clear_all_decode(&src,&v);
        if(!destination(v.target_system,v.target_component))return true;
        type=v.mission_type;
      }
      if(!writable || (expected && !peer(src)))ack(send,s,c,MAV_MISSION_DENIED,type);
      else if(type && !(type==MAV_MISSION_TYPE_ALL && src.msgid==MAVLINK_MSG_ID_MISSION_CLEAR_ALL))ack(send,s,c,MAV_MISSION_UNSUPPORTED,type);
      else if(size>kLimit)ack(send,s,c,MAV_MISSION_NO_SPACE);
      else if(!size){count=expected=0;completed=0;++version;ack(send,s,c,MAV_MISSION_ACCEPTED,type);}
      else {sys=s;comp=c;expected=uint8_t(size);received=retries=0;completed=0;request(send,now);}
      return true;
    }
    case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
      Item item;mavlink_msg_mission_item_int_decode(&src,&item);
      if (!destination(item.target_system,item.target_component))return true;
      if (!writable || !peer(src)){ack(send,s,c,MAV_MISSION_DENIED);return true;}
      if (item.mission_type){ack(send,s,c,MAV_MISSION_UNSUPPORTED,item.mission_type);return true;}
      if (!expected){
        // 终帧 ACK 丢失时仅重认刚提交的同一条记录。
        const bool same=completed && now-completed<2000 && count && item.seq==count-1 &&
            std::memcmp(&item,&banks[bank][count-1],MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN)==0;
        ack(send,s,c,same?MAV_MISSION_ACCEPTED:MAV_MISSION_INVALID_SEQUENCE);return true;
      }
      if (item.seq!=received){request(send,now);return true;}
      const uint8_t result=validate(item);
      if(result!=MAV_MISSION_ACCEPTED){expected=0;ack(send,s,c,result);return true;}
      banks[1-bank][received++]=item;retries=0;
      if(received<expected)request(send,now);
      else {bank=1-bank;count=received;expected=0;completed=now;++version;ack(send,s,c,MAV_MISSION_ACCEPTED);}
      return true;
    }
    case MAVLINK_MSG_ID_MISSION_ACK: {
      mavlink_mission_ack_t v;mavlink_msg_mission_ack_decode(&src,&v);
      if(destination(v.target_system,v.target_component)&&peer(src)&&!v.mission_type&&v.type!=MAV_MISSION_ACCEPTED)expected=0;
      return true;
    }
    default: return false;
    }
  }
};
inline MavService &mavService(){static MavService svc;return svc;}
} // namespace mission
