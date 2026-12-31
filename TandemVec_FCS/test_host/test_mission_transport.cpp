/**
 * @file test_mission_transport.cpp
 * @module 宿主测试/航点传输
 * @brief 覆盖 MAVLink INT 列表事务、来源隔离、重传、ANO HOME 与控制分片拒绝。
 * @frame WGS84 经纬度，NED 垂向反号
 * @units degE7、cm、ms
 * @ref PROTOCOL-001
 */
#include <cassert>
#include <cstdio>
#include "MAVLink.h"
#include "MavMission.h"
using namespace mission;
static mavlink_message_t reply;
static unsigned sent=0;
static void sendReply(const mavlink_message_t &m){reply=m;++sent;}
int main(){
  MavService svc;
  mavlink_message_t m;
  uint8_t extension[128]{};
  mavlink_msg_tunnel_pack(255,190,&m,1,1,0x4743,20,extension);
  assert(!svc.handle(m,sendReply,9,true) && !sent);
  mavlink_msg_tunnel_pack(255,190,&m,2,1,kControlPayload,20,extension);
  assert(svc.handle(m,sendReply,9,true) && !sent);
  mavlink_msg_mission_count_pack(255,190,&m,2,1,2,0,0);
  assert(svc.handle(m,sendReply,10,true)&&!sent);
  mavlink_msg_mission_count_pack(255,190,&m,1,1,129,0,0);
  svc.handle(m,sendReply,10,true);
  assert(mavlink_msg_mission_ack_get_type(&reply)==MAV_MISSION_NO_SPACE);
  mavlink_msg_mission_count_pack(255,190,&m,1,1,2,0,0);
  svc.handle(m,sendReply,10,false);
  assert(mavlink_msg_mission_ack_get_type(&reply)==MAV_MISSION_DENIED && !svc.expected);
  svc.handle(m,sendReply,10,true);
  assert(reply.msgid==MAVLINK_MSG_ID_MISSION_REQUEST_INT && !mavlink_msg_mission_request_int_get_seq(&reply));
  auto item=[&](uint8_t s,int i,int32_t lat){
    mavlink_msg_mission_item_int_pack(s,190,&m,1,1,i,3,16,0,1,2,0,0,NAN,lat,1100000000,10,0);
    svc.handle(m,sendReply,30,true);
  };
  item(254,0,300000000);assert(mavlink_msg_mission_ack_get_type(&reply)==MAV_MISSION_DENIED);
  item(255,1,300000001);assert(!svc.received);
  item(255,0,300000000);assert(svc.received==1&&!svc.count);
  item(255,1,300000001);assert(svc.count==2&&svc.version==1&&!svc.expected);
  item(255,1,300000001);assert(svc.version==1&&mavlink_msg_mission_ack_get_type(&reply)==MAV_MISSION_ACCEPTED);
  mavlink_msg_mission_count_pack(255,190,&m,1,1,1,0,0);
  svc.handle(m,sendReply,50,true);
  for(int i=1;i<=6;++i)svc.tick(sendReply,50+250*i,true);
  assert(!svc.expected&&svc.count==2&&svc.version==1);
  assert(mavlink_msg_mission_ack_get_type(&reply)==MAV_MISSION_OPERATION_CANCELLED);
  svc.handle(m,sendReply,2000,true);item(255,0,910000000);
  assert(svc.count==2&&mavlink_msg_mission_ack_get_type(&reply)==MAV_MISSION_INVALID_PARAM5_X);
  mavlink_msg_mission_request_int_pack(255,190,&m,1,1,1,0);
  svc.handle(m,sendReply,2010,true);
  assert(reply.msgid==73 && mavlink_msg_mission_item_int_get_x(&reply)==300000001);
  mavlink_msg_mission_clear_all_pack(255,190,&m,1,1,0);svc.handle(m,sendReply,2020,true);assert(!svc.count);
  Archive db;GeoPoint point{300000000,1100000000,1200,50,400,{}};
  uint8_t row[22];point.pack(row,1);assert(!db.write(row));point.pack(row,0);assert(db.write(row));
  point.pack(row,1);assert(db.write(row));assert(db.count==2&&db.points[1].lon==1100000000);
  Executive ctl;Observation in={{0,0,10},{},988,true,true,true,true,true,0.f};
  for(int i=0;i<=400;i+=5)ctl.update(i,in);
  in.permission=1900;ctl.update(405,in);assert(ctl.phase==Ready);
  uint8_t packet[118]={1,Piece},result[kReplyBytes];
  put32(packet+2,ctl.ticket);put32(packet+6,1);put32(packet+10,405);
  put16(packet+14,106);put16(packet+16,0);put16(packet+18,99);
  put16(packet+116,checksum(packet,116));assert(exchange(ctl,405,packet,118,result)&&result[2]==Ok);
  packet[1]=Commit;put32(packet+6,2);put16(packet+14,99);put16(packet+16,checksum(packet,16));
  assert(exchange(ctl,405,packet,18,result)&&result[2]==Stale&&!ctl.active());
  std::puts("[PASS] mission transport: addresses, retries, no partial publication, HOME and missing piece");
}
