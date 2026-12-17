#include "protocol/CameraPacketCodec.h"
#include "protocol/GpsNmea.h"
#include "protocol/JpegPacketizer.h"
#include "protocol/MotorPacket.h"
#include "protocol/MotorCommandSimulator.h"

#include <QCoreApplication>
#include <QCommandLineParser>
#include <QDateTime>
#include <QFile>
#include <QHostAddress>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSerialPort>
#include <QTimer>
#include <QUdpSocket>

#include <opencv2/opencv.hpp>

#include <cstdint>
#include <iostream>
#include <vector>

namespace {

QJsonObject loadConfig(const QString &path)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        std::cerr << "Cannot open configuration file: "
                  << path.toStdString() << '\n';
        return {};
    }

    QJsonParseError parseError;
    const QJsonDocument document =
        QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError) {
        std::cerr << "Invalid JSON configuration " << path.toStdString()
                  << ": " << parseError.errorString().toStdString() << '\n';
        return {};
    }
    if (!document.isObject()) {
        std::cerr << "Invalid JSON configuration: "
                  << path.toStdString() << '\n';
        return {};
    }
    return document.object();
}

QString textValue(const QJsonObject &config, const char *key,
                  const QString &fallback)
{
    const QJsonValue value = config.value(QLatin1String(key));
    return value.isUndefined() ? fallback : value.toVariant().toString();
}

int intValue(const QJsonObject &config, const char *key, int fallback)
{
    const QJsonValue value = config.value(QLatin1String(key));
    return value.isUndefined() ? fallback : value.toInt(fallback);
}

bool boolValue(const QJsonObject &config, const char *key, bool fallback)
{
    const QJsonValue value = config.value(QLatin1String(key));
    return value.isUndefined() ? fallback : value.toBool(fallback);
}

} // namespace

int main(int argc, char *argv[])
{
    QCoreApplication app(argc, argv);
    QCoreApplication::setApplicationName("CameraTelemetrySensor");
    QCoreApplication::setApplicationVersion("1.0");

    QString configPath = "config/sensor.json";
    for (int i = 1; i + 1 < argc; ++i) {
        if (QString::fromLocal8Bit(argv[i]) == "--config")
            configPath = QString::fromLocal8Bit(argv[i + 1]);
    }

    const QJsonObject config = loadConfig(configPath);
    if (config.isEmpty())
        return 1;

    QCommandLineParser parser;
    parser.setApplicationDescription(
        "Camera, GPS, and motor-command UDP sensor service");
    parser.addHelpOption();
    parser.addVersionOption();
    parser.addOption({"config", "JSON configuration file", "path", configPath});
    parser.addOption({"receiver", "Laptop 1 IPv4 address",
                      "ip", textValue(config, "receiver_ip", "192.168.0.108")});
    parser.addOption({"camera-port", "Camera UDP port", "port",
                      QString::number(intValue(config, "camera_port", 5004))});
    parser.addOption({"gps-port", "GPS UDP port", "port",
                      QString::number(intValue(config, "gps_port", 5005))});
    parser.addOption({"motor-command-port", "Motor command UDP port", "port",
                      QString::number(intValue(config, "motor_command_port", 5006))});
    parser.addOption({"motor-ack-port", "Motor ACK UDP port", "port",
                      QString::number(intValue(config, "motor_ack_port", 5007))});
    parser.addOption({"camera", "Camera device index or V4L2 path",
                      "device", textValue(config, "camera_device", "0")});
    parser.addOption({"width", "Camera width", "pixels",
                      QString::number(intValue(config, "camera_width", 640))});
    parser.addOption({"height", "Camera height", "pixels",
                      QString::number(intValue(config, "camera_height", 480))});
    parser.addOption({"fps", "Camera FPS", "fps",
                      QString::number(intValue(config, "camera_fps", 30))});
    parser.addOption({"gps-device", "GPS UART device", "path",
                      textValue(config, "gps_serial_port", "")});
    parser.addOption({"gps-baud", "GPS UART baud", "baud",
                      QString::number(intValue(config, "gps_baud", 9600))});
    parser.addOption({"gps-simulated", "Enable simulated GPS (true/false)",
                      "enabled",
                      boolValue(config, "gps_simulated", true) ? "true" : "false"});
    parser.process(app);

    QHostAddress receiver(parser.value("receiver"));
    if (receiver.isNull() || receiver.protocol() != QAbstractSocket::IPv4Protocol) {
        std::cerr << "Invalid receiver IPv4 address\n";
        return 1;
    }

    const quint16 cameraPort =
        static_cast<quint16>(parser.value("camera-port").toUInt());
    const quint16 gpsPort =
        static_cast<quint16>(parser.value("gps-port").toUInt());
    const quint16 motorCommandPort =
        static_cast<quint16>(parser.value("motor-command-port").toUInt());
    const quint16 motorAckPort =
        static_cast<quint16>(parser.value("motor-ack-port").toUInt());
    if (cameraPort == 0 || gpsPort == 0 ||
        motorCommandPort == 0 || motorAckPort == 0 ||
        parser.value("camera-port").toUInt() > 65535 ||
        parser.value("gps-port").toUInt() > 65535 ||
        parser.value("motor-command-port").toUInt() > 65535 ||
        parser.value("motor-ack-port").toUInt() > 65535) {
        std::cerr << "UDP ports must be in the range 1-65535\n";
        return 1;
    }
    const int width = parser.value("width").toInt();
    const int height = parser.value("height").toInt();
    const int fps = parser.value("fps").toInt();
    if (width <= 0 || height <= 0 || fps <= 0) {
        std::cerr << "Invalid camera resolution or FPS\n";
        return 1;
    }
    const bool simulatedGps =
        parser.value("gps-simulated").compare("true", Qt::CaseInsensitive) == 0;
    const int gpsBaud = parser.value("gps-baud").toInt();
    if (!simulatedGps && gpsBaud <= 0) {
        std::cerr << "Invalid GPS UART baud rate\n";
        return 1;
    }

    QUdpSocket cameraGpsSocket;
    cv::VideoCapture camera;
    const QString cameraDevice = parser.value("camera");
    bool cameraIndex = false;
    const int deviceIndex = cameraDevice.toInt(&cameraIndex);
    const bool cameraOpened = cameraIndex
        ? camera.open(deviceIndex, cv::CAP_V4L2)
        : camera.open(cameraDevice.toStdString(), cv::CAP_V4L2);

    if (cameraOpened) {
        if (!camera.set(cv::CAP_PROP_FRAME_WIDTH, width))
            std::cerr << "Camera could not set requested width: " << width << '\n';
        if (!camera.set(cv::CAP_PROP_FRAME_HEIGHT, height))
            std::cerr << "Camera could not set requested height: " << height << '\n';
        if (!camera.set(cv::CAP_PROP_FPS, fps))
            std::cerr << "Camera could not set requested FPS: " << fps << '\n';
        std::cout << "Camera opened: " << cameraDevice.toStdString() << '\n';
    } else {
        std::cerr << "Camera unavailable: "
                  << cameraDevice.toStdString() << '\n';
        return 1;
    }

    QSerialPort serial;
    QByteArray serialBuffer;
    Protocol::GpsFix latestGps;
    bool haveGps = false;
    qint64 lastGpsReadingMs = -1;

    if (!simulatedGps) {
        const QString gpsDevice = parser.value("gps-device");
        if (!gpsDevice.isEmpty()) {
            serial.setPortName(gpsDevice);
            serial.setBaudRate(parser.value("gps-baud").toInt());
            if (serial.open(QIODevice::ReadOnly)) {
                QObject::connect(&serial, &QSerialPort::readyRead, &app, [&]() {
                    serialBuffer += serial.readAll();
                    while (serialBuffer.contains('\n')) {
                        const int end = serialBuffer.indexOf('\n');
                        const QByteArray line =
                            serialBuffer.left(end).trimmed();
                        serialBuffer.remove(0, end + 1);
                        Protocol::GpsFix fix;
                        if (Protocol::parseNmea(line.toStdString(), fix) &&
                            fix.valid) {
                            latestGps = fix;
                            haveGps = true;
                            lastGpsReadingMs =
                                QDateTime::currentMSecsSinceEpoch();
                        }
                    }
                });
                QObject::connect(
                    &serial, &QSerialPort::errorOccurred,
                    &app, [&](QSerialPort::SerialPortError error) {
                        if (error != QSerialPort::NoError) {
                            std::cerr << "GPS UART error: "
                                      << serial.errorString().toStdString()
                                      << '\n';
                        }
                    });
                std::cout << "GPS UART opened: "
                          << gpsDevice.toStdString() << '\n';
            } else {
                std::cerr << "GPS UART unavailable: "
                          << serial.errorString().toStdString()
                          << "; simulated mode remains disabled\n";
            }
        } else {
            std::cerr << "GPS serial port is empty; real GPS data unavailable\n";
        }
    }

    uint32_t frameId = 0;
    int cameraReadFailures = 0;
    QTimer cameraTimer;
    cameraTimer.setInterval(qMax(1, 1000 / fps));
    QObject::connect(&cameraTimer, &QTimer::timeout, &app, [&]() {
        if (!cameraOpened)
            return;

        cv::Mat frame;
        if (!camera.read(frame) || frame.empty()) {
            ++cameraReadFailures;
            if (cameraReadFailures == 1 ||
                cameraReadFailures % (fps * 5) == 0) {
                std::cerr << "Camera frame read failed "
                          << cameraReadFailures << " time(s)\n";
            }
            return;
        }
        cameraReadFailures = 0;

        std::vector<uchar> jpeg;
        if (!cv::imencode(".jpg", frame, jpeg,
                          {cv::IMWRITE_JPEG_QUALITY, 80})) {
            std::cerr << "JPEG encoding failed\n";
            return;
        }

        Protocol::UdpPacketList packets;
        const uint32_t timestamp = static_cast<uint32_t>(
            QDateTime::currentMSecsSinceEpoch());
        if (!Protocol::packetizeJpegFrame(
                jpeg, ++frameId, timestamp, packets))
            return;

        for (const auto &packet : packets) {
            const qint64 sent = cameraGpsSocket.writeDatagram(
                reinterpret_cast<const char *>(packet.data()),
                packet.size(),
                receiver,
                cameraPort);
            if (sent != static_cast<qint64>(packet.size())) {
                std::cerr << "Camera UDP send failed: "
                          << cameraGpsSocket.errorString().toStdString()
                          << '\n';
            }
        }
    });
    cameraTimer.start();

    uint64_t gpsSequence = 0;
    QTimer gpsTimer;
    gpsTimer.setInterval(1000);
    QObject::connect(&gpsTimer, &QTimer::timeout, &app, [&]() {
        Protocol::GpsFix fix = latestGps;
        QString source = "gps_sensor";
        if (simulatedGps) {
            fix = {17.3850, 78.4867, 500.0, 1, 8, true};
            source = "gps_simulated";
        } else {
            if (!haveGps) {
                return;
            }
            const qint64 now =
                QDateTime::currentMSecsSinceEpoch();
            if (!Protocol::isGpsFixFresh(
                    lastGpsReadingMs, now, 5000)) {
                return;
            }
        }

        const qint64 timestamp =
            QDateTime::currentMSecsSinceEpoch();
        QJsonObject gpsData{
            {"type", "gps_telemetry"},
            {"version", 1},
            {"latitude", fix.latitude},
            {"longitude", fix.longitude},
            {"altitude_m", fix.altitudeM},
            {"fix_quality", fix.fixQuality},
            {"satellite_count", fix.satellites},
            {"timestamp_ms", timestamp},
            {"sequence", static_cast<qint64>(++gpsSequence)},
            {"data_source", source}
        };

        const QByteArray datagram =
            QJsonDocument(gpsData).toJson(QJsonDocument::Compact);
        if (cameraGpsSocket.writeDatagram(
                datagram, receiver, gpsPort) != datagram.size()) {
            std::cerr << "GPS UDP send failed: "
                      << cameraGpsSocket.errorString().toStdString()
                      << '\n';
        }
    });
    gpsTimer.start();

    QUdpSocket motorCommandSocket;
    QUdpSocket motorAckSocket;
    Protocol::MotorCommandSimulator motorSimulator(
        boolValue(config, "motor_simulation_enabled", false));
    if (!motorCommandSocket.bind(
            QHostAddress::AnyIPv4, motorCommandPort,
            QUdpSocket::ShareAddress)) {
        std::cerr << "Motor command UDP bind failed: "
                  << motorCommandSocket.errorString().toStdString()
                  << '\n';
    } else {
        QObject::connect(
            &motorCommandSocket, &QUdpSocket::readyRead,
            &app, [&]() {
                while (motorCommandSocket.hasPendingDatagrams()) {
                    const qint64 pendingSize =
                        motorCommandSocket.pendingDatagramSize();
                    if (pendingSize != 12) {
                        QByteArray discard(
                            1, Qt::Uninitialized);
                        motorCommandSocket.readDatagram(
                            discard.data(), discard.size());
                        std::cerr << "Rejected motor datagram with "
                                     "invalid length\n";
                        continue;
                    }
                    QByteArray datagram(
                        static_cast<int>(pendingSize),
                        Qt::Uninitialized);
                    QHostAddress sender;
                    quint16 senderPort = 0;
                    if (motorCommandSocket.readDatagram(
                            datagram.data(), datagram.size(),
                            &sender, &senderPort) != 12)
                        continue;

                    if (sender != receiver) {
                        std::cerr << "Ignored motor command from unexpected source "
                                  << sender.toString().toStdString() << '\n';
                        continue;
                    }

                    const auto result = motorSimulator.processDatagram(
                        reinterpret_cast<const uint8_t *>(datagram.constData()),
                        static_cast<std::size_t>(datagram.size()));
                    if (!result.valid) {
                        std::cerr << "Rejected invalid motor command or CRC\n";
                        continue;
                    }
                    if (!result.duplicate && result.simulated) {
                        std::cout << result.logLabel << " · command ID "
                                  << result.command.commandId << '\n';
                    } else if (result.duplicate) {
                        std::cout << "Ignored duplicate motor command · ID "
                                  << result.command.commandId << '\n';
                    } else {
                        std::cout << "MOTOR SIMULATION DISABLED · command rejected · ID "
                                  << result.command.commandId << '\n';
                    }

                    const auto ack =
                        Protocol::encodeMotorPacket(result.acknowledgement);
                    const qint64 ackSent = motorAckSocket.writeDatagram(
                        reinterpret_cast<const char *>(ack.data()),
                        static_cast<qint64>(ack.size()),
                        receiver,
                        motorAckPort);
                    if (ackSent != static_cast<qint64>(ack.size())) {
                        std::cerr << "Motor ACK send failed: "
                                  << motorAckSocket.errorString().toStdString()
                                  << '\n';
                    }
                }
            });
    }

    std::cout << "SensorService running\n";
    std::cout << "Receiver: " << receiver.toString().toStdString() << '\n';
    std::cout << "Camera UDP port: " << cameraPort << '\n';
    std::cout << "GPS UDP port: " << gpsPort << '\n';
    std::cout << "Motor command UDP port: " << motorCommandPort
              << " (physical motor output permanently disabled)\n";
    std::cout << "Motor simulation: "
              << (boolValue(config, "motor_simulation_enabled", false) ? "enabled\n" : "disabled\n");
    std::cout << "Motor ACK UDP port: " << motorAckPort << '\n';
    std::cout << "GPS data source: "
              << (simulatedGps ? "gps_simulated" : "gps_sensor") << '\n';

    return app.exec();
}
