#ifndef MOTOR_COMMAND_SIMULATOR_H
#define MOTOR_COMMAND_SIMULATOR_H

#include "MotorPacket.h"

#include <deque>
#include <unordered_set>

namespace Protocol {

struct MotorSimulationResult {
    bool valid = false;
    bool duplicate = false;
    bool simulated = false;
    MotorPacket command{};
    MotorPacket acknowledgement{};
    const char *logLabel = "";
};

// This simulator has no hardware or UART output interface by design.
class MotorCommandSimulator {
public:
    explicit MotorCommandSimulator(bool enabled) : enabled_(enabled) {}

    MotorSimulationResult processDatagram(const uint8_t *bytes, std::size_t size) {
        MotorSimulationResult result;
        if (!decodeMotorPacket(bytes, size, result.command) || result.command.type != 1)
            return result;
        result.valid = true;
        const auto inserted = seen_.insert(result.command.commandId).second;
        if (inserted) {
            order_.push_back(result.command.commandId);
            if (order_.size() > MaxRememberedCommands) {
                seen_.erase(order_.front());
                order_.pop_front();
            }
        } else {
            result.duplicate = true;
        }
        result.simulated = enabled_;
        if (enabled_) {
            result.logLabel = result.command.direction == 1 ? "SIMULATED LEFT" :
                              result.command.direction == 2 ? "SIMULATED RIGHT" :
                                                             "SIMULATED STOP";
        }
        // ACK status 1 means accepted by this simulator, never physical execution.
        result.acknowledgement = {2, uint8_t(enabled_ ? 1 : 0), result.command.commandId, 0};
        return result;
    }

    std::size_t rememberedCommandCount() const { return seen_.size(); }

private:
    static constexpr std::size_t MaxRememberedCommands = 4096;
    bool enabled_ = false;
    std::unordered_set<uint32_t> seen_;
    std::deque<uint32_t> order_;
};

} // namespace Protocol
#endif
