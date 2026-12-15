
#ifndef CAMERA_PACKET_H
#define CAMERA_PACKET_H

#include <cstdint>

namespace Protocol
{

constexpr uint8_t CAMERA_VERSION = 1;
constexpr uint16_t CAMERA_HEADER_SIZE = 20;
constexpr uint16_t MAX_UDP_PACKET_SIZE = 1200;
constexpr uint16_t MAX_JPEG_CHUNK_SIZE =
    MAX_UDP_PACKET_SIZE - CAMERA_HEADER_SIZE;

struct CameraPacketHeader
{
    uint8_t magic[4];          // CTVD
    uint8_t version;           // Protocol version
    uint8_t flags;             // Reserved, initially zero

    uint32_t frameId;          // Frame identifier
    uint16_t chunkIndex;       // Current chunk number
    uint16_t totalChunks;      // Total chunks in frame

    uint32_t timestamp;        // Timestamp in milliseconds
    uint16_t payloadLength;    // JPEG data size in this packet
};

}

#endif
