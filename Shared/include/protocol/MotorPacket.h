#ifndef MOTOR_PACKET_H
#define MOTOR_PACKET_H
#include "CameraPacketCodec.h"
#include <array>
namespace Protocol {
struct MotorPacket { uint8_t type=1, direction=0; uint32_t commandId=0; uint16_t rpm=0; };
inline bool isValidMotorCommandId(uint32_t commandId) {
    return commandId != 0;
}
inline uint16_t crc16Ccitt(const uint8_t* p, std::size_t n) { uint16_t c=0xffff; for(size_t i=0;i<n;++i){ c^=uint16_t(p[i])<<8; for(int b=0;b<8;++b)c=(c&0x8000)?uint16_t((c<<1)^0x1021):uint16_t(c<<1); } return c; }
inline std::array<uint8_t,12> encodeMotorPacket(const MotorPacket& m) { std::array<uint8_t,12> b{}; b[0]=0xaa;b[1]=1;b[2]=m.type;b[3]=m.direction;writeUint32(&b[4],m.commandId);writeUint16(&b[8],m.rpm);writeUint16(&b[10],crc16Ccitt(b.data(),10));return b; }
inline bool decodeMotorPacket(const uint8_t* b,std::size_t n,MotorPacket& m) { if(!b||n!=12||b[0]!=0xaa||b[1]!=1||(b[2]!=1&&b[2]!=2)||readUint16(b+10)!=crc16Ccitt(b,10))return false; m={b[2],b[3],readUint32(b+4),readUint16(b+8)}; if(!isValidMotorCommandId(m.commandId))return false; if(m.type==1&&(m.direction>2||(m.direction==0?m.rpm!=0:(m.rpm!=50&&m.rpm!=60&&m.rpm!=70))))return false; if(m.type==2&&(m.direction>3||m.rpm!=0))return false; return true; }
}
#endif
