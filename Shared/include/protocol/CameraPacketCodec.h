
#ifndef CAMERA_PACKET_CODEC_H
#define CAMERA_PACKET_CODEC_H

#include "CameraPacket.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace Protocol
{

using CameraHeaderBytes =
    std::array<uint8_t, CAMERA_HEADER_SIZE>;

// Write a 16-bit number in big-endian order.
inline void writeUint16(uint8_t* buffer, uint16_t value)
{
    buffer[0] = static_cast<uint8_t>(value >> 8);
    buffer[1] = static_cast<uint8_t>(value);
}

// Write a 32-bit number in big-endian order.
inline void writeUint32(uint8_t* buffer, uint32_t value)
{
    buffer[0] = static_cast<uint8_t>(value >> 24);
    buffer[1] = static_cast<uint8_t>(value >> 16);
    buffer[2] = static_cast<uint8_t>(value >> 8);
    buffer[3] = static_cast<uint8_t>(value);
}

// Read a 16-bit big-endian number.
inline uint16_t readUint16(const uint8_t* buffer)
{
    return (static_cast<uint16_t>(buffer[0]) << 8) |
            static_cast<uint16_t>(buffer[1]);
}

// Read a 32-bit big-endian number.
inline uint32_t readUint32(const uint8_t* buffer)
{
    return (static_cast<uint32_t>(buffer[0]) << 24) |
           (static_cast<uint32_t>(buffer[1]) << 16) |
           (static_cast<uint32_t>(buffer[2]) << 8) |
            static_cast<uint32_t>(buffer[3]);
}

// Convert the header into exactly 20 bytes.
inline CameraHeaderBytes encodeCameraHeader(
    const CameraPacketHeader& header)
{
    CameraHeaderBytes bytes{};

    for (int i = 0; i < 4; ++i)
        bytes[i] = header.magic[i];

    bytes[4] = header.version;
    bytes[5] = header.flags;

    writeUint32(&bytes[6], header.frameId);
    writeUint16(&bytes[10], header.chunkIndex);
    writeUint16(&bytes[12], header.totalChunks);
    writeUint32(&bytes[14], header.timestamp);
    writeUint16(&bytes[18], header.payloadLength);

    return bytes;
}

// Convert received bytes back into a header.
inline bool decodeCameraHeader(
    const uint8_t* bytes,
    std::size_t length,
    CameraPacketHeader& header)
{
    if (bytes == nullptr || length < CAMERA_HEADER_SIZE)
        return false;

    if (bytes[0] != 'C' ||
        bytes[1] != 'T' ||
        bytes[2] != 'V' ||
        bytes[3] != 'D')
        return false;

    header.magic[0] = bytes[0];
    header.magic[1] = bytes[1];
    header.magic[2] = bytes[2];
    header.magic[3] = bytes[3];

    header.version = bytes[4];
    header.flags = bytes[5];

    header.frameId = readUint32(&bytes[6]);
    header.chunkIndex = readUint16(&bytes[10]);
    header.totalChunks = readUint16(&bytes[12]);
    header.timestamp = readUint32(&bytes[14]);
    header.payloadLength = readUint16(&bytes[18]);

    if (header.version != CAMERA_VERSION)
        return false;

    // Only flags value 0 is currently supported.
    if (header.flags != 0)
        return false;
    if (header.totalChunks == 0 ||
        header.chunkIndex >= header.totalChunks)
        return false;

    if (header.payloadLength == 0 ||
        header.payloadLength > MAX_JPEG_CHUNK_SIZE)
        return false;

    if (length != CAMERA_HEADER_SIZE + header.payloadLength)
        return false;

    return true;
}

}

#endif
