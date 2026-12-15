#ifndef JPEG_PACKETIZER_H
#define JPEG_PACKETIZER_H

#include "CameraPacketCodec.h"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace Protocol
{

using UdpPacket = std::vector<uint8_t>;
using UdpPacketList = std::vector<UdpPacket>;

inline bool packetizeJpegFrame(
    const std::vector<uint8_t>& jpeg,
    uint32_t frameId,
    uint32_t timestamp,
    UdpPacketList& packets)
{
    if (jpeg.empty())
        return false;

    const std::size_t totalChunks =
        (jpeg.size() + MAX_JPEG_CHUNK_SIZE - 1) /
        MAX_JPEG_CHUNK_SIZE;

    if (totalChunks > std::numeric_limits<uint16_t>::max())
        return false;

    UdpPacketList result;
    result.reserve(totalChunks);

    for (std::size_t index = 0; index < totalChunks; ++index)
    {
        const std::size_t offset = index * MAX_JPEG_CHUNK_SIZE;

        const std::size_t payloadSize = std::min(
            static_cast<std::size_t>(MAX_JPEG_CHUNK_SIZE),
            jpeg.size() - offset
        );

        CameraPacketHeader header{};

        header.magic[0] = 'C';
        header.magic[1] = 'T';
        header.magic[2] = 'V';
        header.magic[3] = 'D';

        header.version = CAMERA_VERSION;
        header.flags = 0;
        header.frameId = frameId;
        header.chunkIndex = static_cast<uint16_t>(index);
        header.totalChunks = static_cast<uint16_t>(totalChunks);
        header.timestamp = timestamp;
        header.payloadLength = static_cast<uint16_t>(payloadSize);

        const auto headerBytes = encodeCameraHeader(header);

        UdpPacket packet;
        packet.reserve(CAMERA_HEADER_SIZE + payloadSize);

        packet.insert(packet.end(), headerBytes.begin(), headerBytes.end());

        packet.insert(
            packet.end(),
            jpeg.begin() + offset,
            jpeg.begin() + offset + payloadSize
        );

        result.push_back(std::move(packet));
    }

    packets = std::move(result);
    return true;
}

}

#endif