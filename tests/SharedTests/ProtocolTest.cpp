#include "protocol/CameraPacketCodec.h"
#include "protocol/JpegPacketizer.h"
#include "protocol/GpsNmea.h"
#include "protocol/MotorPacket.h"
#include "protocol/MotorCommandSimulator.h"

#include <cassert>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

int main()
{
    std::vector<uint8_t> jpeg(2400, 0x5a);
    Protocol::UdpPacketList packets;
    assert(Protocol::packetizeJpegFrame(jpeg, 9, 44, packets));
    assert(packets.size() == 3);
    assert(packets.front().size() == Protocol::MAX_UDP_PACKET_SIZE);

    Protocol::CameraPacketHeader header{};
    assert(Protocol::decodeCameraHeader(
        packets.front().data(), packets.front().size(), header));
    assert(header.frameId == 9);
    assert(header.chunkIndex == 0);
    assert(header.totalChunks == 3);
    assert(header.timestamp == 44);

    Protocol::GpsFix fix;
    assert(Protocol::parseNmea(
        "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47",
        fix));
    assert(fix.valid);
    assert(fix.fixQuality == 1);
    assert(fix.satellites == 8);
    assert(!Protocol::parseNmea("$GPGGA,broken*00", fix));
    assert(Protocol::isGpsFixFresh(1000, 5499, 5000));
    assert(!Protocol::isGpsFixFresh(1000, 6001, 5000));

    Protocol::MotorPacket command{1, 1, 0x12345678, 60};
    Protocol::MotorPacket decoded{};
    const auto encoded = Protocol::encodeMotorPacket(command);
    assert(Protocol::decodeMotorPacket(encoded.data(), encoded.size(), decoded));
    assert(decoded.commandId == command.commandId);

    auto damaged = encoded;
    damaged[4] ^= 1;
    assert(!Protocol::decodeMotorPacket(damaged.data(), damaged.size(), decoded));

    Protocol::MotorPacket invalid{1, 1, 7, 55};
    const auto invalidBytes = Protocol::encodeMotorPacket(invalid);
    assert(!Protocol::decodeMotorPacket(
        invalidBytes.data(), invalidBytes.size(), decoded));

    Protocol::MotorPacket zeroId{1, 1, 0, 60};
    const auto zeroIdBytes = Protocol::encodeMotorPacket(zeroId);
    assert(!Protocol::decodeMotorPacket(
        zeroIdBytes.data(), zeroIdBytes.size(), decoded));

    Protocol::MotorPacket ack{2, 0, 0x12345678, 0};
    const auto ackBytes = Protocol::encodeMotorPacket(ack);
    assert(ackBytes.size() == 12);
    assert(Protocol::decodeMotorPacket(
        ackBytes.data(), ackBytes.size(), decoded));
    assert(decoded.type == 2 && decoded.direction == 0 &&
           decoded.commandId == ack.commandId && decoded.rpm == 0);

    Protocol::MotorCommandSimulator simulator(true);
    const Protocol::MotorPacket commands[] = {
        {1, 1, 101, 50}, // Left
        {1, 2, 102, 60}, // Right
        {1, 0, 103, 0}   // Stop
    };
    const char *labels[] = {"SIMULATED LEFT", "SIMULATED RIGHT", "SIMULATED STOP"};
    for (std::size_t i = 0; i < 3; ++i) {
        const auto commandBytes = Protocol::encodeMotorPacket(commands[i]);
        const auto result = simulator.processDatagram(commandBytes.data(), commandBytes.size());
        assert(result.valid && result.simulated && !result.duplicate);
        assert(result.acknowledgement.type == 2);
        assert(result.acknowledgement.direction == 1); // accepted by simulator
        assert(result.acknowledgement.commandId == commands[i].commandId);
        assert(result.logLabel == std::string(labels[i]));
        const auto responseBytes = Protocol::encodeMotorPacket(result.acknowledgement);
        Protocol::MotorPacket response{};
        assert(Protocol::decodeMotorPacket(responseBytes.data(), responseBytes.size(), response));
        assert(response.direction == 1 && response.commandId == commands[i].commandId);
    }
    const auto duplicateBytes = Protocol::encodeMotorPacket(commands[0]);
    const auto duplicate = simulator.processDatagram(duplicateBytes.data(), duplicateBytes.size());
    assert(duplicate.valid && duplicate.duplicate && duplicate.simulated);
    assert(duplicate.acknowledgement.direction == 1);
    assert(simulator.rememberedCommandCount() == 3);
    auto damagedCommand = duplicateBytes;
    damagedCommand[5] ^= 0x20;
    assert(!simulator.processDatagram(damagedCommand.data(), damagedCommand.size()).valid);

    Protocol::MotorCommandSimulator disabledSimulator(false);
    const auto disabled = disabledSimulator.processDatagram(duplicateBytes.data(), duplicateBytes.size());
    assert(disabled.valid && !disabled.simulated);
    assert(disabled.acknowledgement.direction == 0);

    std::cout << "Protocol tests passed\n";
    return 0;
}
