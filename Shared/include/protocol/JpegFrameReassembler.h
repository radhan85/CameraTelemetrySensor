#ifndef JPEG_FRAME_REASSEMBLER_H
#define JPEG_FRAME_REASSEMBLER_H

#include "CameraPacketCodec.h"
#include <chrono>
#include <map>
#include <optional>
#include <vector>

namespace Protocol {

class JpegFrameReassembler {
public:
    using Clock = std::chrono::steady_clock;
    using Frame = std::vector<uint8_t>;
    explicit JpegFrameReassembler(std::chrono::milliseconds timeout = std::chrono::milliseconds(500),
                                  std::size_t maxFrameBytes = 8 * 1024 * 1024,
                                  std::size_t maxFrames = 8)
        : timeout_(timeout), maxFrameBytes_(maxFrameBytes), maxFrames_(maxFrames) {}

    std::optional<Frame> accept(const uint8_t* data, std::size_t size, Clock::time_point now = Clock::now()) {
        cleanup(now);
        CameraPacketHeader h{};
        if (!decodeCameraHeader(data, size, h)) return {};
        const std::size_t maximumChunks = (maxFrameBytes_ + MAX_JPEG_CHUNK_SIZE - 1) / MAX_JPEG_CHUNK_SIZE;
        if (h.totalChunks > maximumChunks) return {};
        auto it = frames_.find(h.frameId);
        if (it == frames_.end()) {
            if (frames_.size() >= maxFrames_) frames_.erase(frames_.begin());
            FrameState state; state.chunks.resize(h.totalChunks); state.timestamp = h.timestamp; state.started = now;
            it = frames_.emplace(h.frameId, std::move(state)).first;
        }
        auto& f = it->second;
        if (f.chunks.size() != h.totalChunks || f.timestamp != h.timestamp) { frames_.erase(it); return {}; }
        auto& chunk = f.chunks[h.chunkIndex];
        if (!chunk.empty()) return {}; // duplicate is harmless
        if (f.bytes + h.payloadLength > maxFrameBytes_) { frames_.erase(it); return {}; }
        chunk.assign(data + CAMERA_HEADER_SIZE, data + size); f.bytes += h.payloadLength; ++f.received;
        if (f.received != f.chunks.size()) return {};
        Frame result; result.reserve(f.bytes);
        for (const auto& part : f.chunks) result.insert(result.end(), part.begin(), part.end());
        frames_.erase(it); return result;
    }
    void cleanup(Clock::time_point now = Clock::now()) {
        for (auto it = frames_.begin(); it != frames_.end();) {
            if (now - it->second.started >= timeout_) it = frames_.erase(it); else ++it;
        }
    }
    std::size_t pendingFrames() const { return frames_.size(); }
private:
    struct FrameState { std::vector<Frame> chunks; std::size_t bytes=0, received=0; uint32_t timestamp=0; Clock::time_point started; };
    std::chrono::milliseconds timeout_; std::size_t maxFrameBytes_, maxFrames_;
    std::map<uint32_t, FrameState> frames_;
};
}
#endif
