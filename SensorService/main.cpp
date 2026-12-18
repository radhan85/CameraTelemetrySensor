#include "protocol/CameraPacketCodec.h"
#include "protocol/GpsNmea.h"
#include "protocol/JpegPacketizer.h"
#include "gps/gps_reader.hpp"
#include "uart/uart_reader.hpp"

#include <QCoreApplication>
#include <QCommandLineParser>
#include <QDateTime>
#include <QFile>
#include <QHostAddress>
#include <QJsonDocument>
#include <QJsonObject>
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
    parser.addOption({"camera", "Camera device index or V4L2 path",
                      "device", textValue(config, "camera_device", "0")});
    parser.addOption({"width", "Camera width", "pixels",
                      QString::number(intValue(config, "camera_width", 640))});
    parser.addOption({"height", "Camera height", "pixels",
                      QString::number(intValue(config, "camera_height", 480))});
    parser.addOption({"fps", "Camera FPS", "fps",
                      QString::number(intValue(config, "camera_fps", 30))});
    parser.addOption({"gps-device", "GPS UART device", "path",
                      textValue(config, "gps_serial_port", "/dev/gps_controller")});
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
    if (cameraPort == 0 || gpsPort == 0 ||
        motorCommandPort == 0 ||
        parser.value("camera-port").toUInt() > 65535 ||
        parser.value("gps-port").toUInt() > 65535 ||
        parser.value("motor-command-port").toUInt() > 65535) {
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
                  << cameraDevice.toStdString()
                  << "; continuing UART and GPS service without video\n";
    }

    const QString gpsDevice = parser.value("gps-device");
    GpsReader gpsReader;
    QObject::connect(&gpsReader, &GpsReader::deviceConnected, &app,
                     [&](const QString &device) {
        std::cout << "[UART] GPS connected for monitoring: "
                  << device.toStdString() << " at " << gpsBaud
                  << " baud, 8N1, no flow control\n";
    });
    QObject::connect(&gpsReader, &GpsReader::deviceDisconnected, &app,
                     [](const QString &device) {
        std::cerr << "[UART] GPS disconnected; retrying "
                  << device.toStdString() << '\n';
    });
    QObject::connect(&gpsReader, &GpsReader::nmeaLineReceived, &app,
                     [](const QString &line) {
        std::cout << "GPS UART RX: " << line.toStdString() << std::endl;
    });
    QObject::connect(&gpsReader, &GpsReader::errorMessage, &app,
                     [](const QString &message) {
        std::cerr << "GPS UART: " << message.toStdString() << '\n';
    });
    if (!simulatedGps)
        gpsReader.start(gpsDevice, gpsBaud);

    const bool motorUartEnabled = boolValue(config, "motor_uart_enabled", false);
    const bool motorUartMonitor = boolValue(config, "motor_uart_monitor", true);
    const QString motorDevice =
        textValue(config, "motor_serial_port", "/dev/motor_controller");
    const int motorBaud = intValue(config, "motor_baud", 115200);
    const QString motorLineEnding =
        textValue(config, "motor_line_ending", "lf").toLower();
    QByteArray motorTerminator;
    if (motorLineEnding == "lf") motorTerminator = "\n";
    else if (motorLineEnding == "cr") motorTerminator = "\r";
    else if (motorLineEnding == "crlf") motorTerminator = "\r\n";
    else if (motorLineEnding != "none") {
        std::cerr << "Invalid motor_line_ending; expected none, lf, cr, or crlf\n";
        return 1;
    }

    UartReader motorUart;
    bool motorSerialReady = false;
    QObject::connect(&motorUart, &UartReader::deviceConnected, &app,
                     [&](const QString &device) {
        motorSerialReady = motorUartEnabled;
        std::cout << "[UART] Motor connected for "
                  << (motorUartEnabled ? "monitoring and forwarding" : "monitoring only")
                  << ": " << device.toStdString() << " at " << motorBaud
                  << " baud, 8N1, no flow control\n";
    });
    QObject::connect(&motorUart, &UartReader::deviceDisconnected, &app,
                     [&](const QString &device) {
        motorSerialReady = false;
        std::cerr << "[UART] Motor disconnected; retrying "
                  << device.toStdString() << '\n';
    });
    QObject::connect(&motorUart, &UartReader::bytesReceived, &app,
                     [](const QByteArray &bytes) {
        QByteArray readable;
        readable.reserve(bytes.size());
        for (const char byte : bytes) {
            const unsigned char value = static_cast<unsigned char>(byte);
            if (value == '\r') readable += "\\r";
            else if (value == '\n') readable += "\\n";
            else if (value == '\t') readable += "\\t";
            else if (value >= 32 && value <= 126) readable += static_cast<char>(value);
            else readable += '.';
        }
        std::cout << "Motor UART RX (" << bytes.size() << " bytes) hex: "
                  << bytes.toHex(' ').constData() << " | text: "
                  << readable.constData() << std::endl;
    });
    QObject::connect(&motorUart, &UartReader::errorMessage, &app,
                     [](const QString &message) {
        std::cerr << "Motor UART: " << message.toStdString() << '\n';
    });
    if (motorUartEnabled || motorUartMonitor) {
        motorUart.start(motorDevice, motorBaud,
                        motorUartEnabled ? QIODevice::ReadWrite : QIODevice::ReadOnly);
    }

    QObject::connect(&app, &QCoreApplication::aboutToQuit, &app, [&]() {
        if (motorUartEnabled && motorSerialReady) {
            const QByteArray stopCommand = QByteArray("0,0") + motorTerminator;
            if (!motorUart.writeBytes(stopCommand))
                std::cerr << "Could not send motor stop command during shutdown\n";
        }
    });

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
        Protocol::GpsFix fix;
        QString source = "gps_sensor";
        if (simulatedGps) {
            fix = {17.3850, 78.4867, 500.0, 1, 8, true};
            source = "gps_simulated";
        } else if (!gpsReader.latestFreshFix(
                       fix, QDateTime::currentMSecsSinceEpoch(), 5000)) {
            return;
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
    if (!motorCommandSocket.bind(
            QHostAddress::AnyIPv4, motorCommandPort,
            QUdpSocket::ShareAddress)) {
        std::cerr << "Motor command UDP bind failed: "
                  << motorCommandSocket.errorString().toStdString() << '\n';
    } else {
        QObject::connect(&motorCommandSocket, &QUdpSocket::readyRead,
                         &app, [&]() {
            while (motorCommandSocket.hasPendingDatagrams()) {
                const qint64 pendingSize = motorCommandSocket.pendingDatagramSize();
                if (pendingSize <= 0 || pendingSize > 1200) {
                    QByteArray discard(1, Qt::Uninitialized);
                    motorCommandSocket.readDatagram(discard.data(), discard.size());
                    std::cerr << "Rejected motor datagram with invalid length\n";
                    continue;
                }

                QByteArray datagram(static_cast<int>(pendingSize), Qt::Uninitialized);
                QHostAddress sender;
                quint16 senderPort = 0;
                if (motorCommandSocket.readDatagram(
                        datagram.data(), datagram.size(), &sender, &senderPort) != pendingSize)
                    continue;
                datagram.resize(static_cast<int>(pendingSize));

                if (sender != receiver) {
                    std::cerr << "Ignored motor command from unexpected source "
                              << sender.toString().toStdString() << '\n';
                    continue;
                }

                const QByteArray command = datagram.trimmed();
                if (command != "L,500" && command != "R,500" && command != "0,0") {
                    std::cerr << "Rejected unsupported motor command\n";
                    continue;
                }
                if (!motorUartEnabled || !motorSerialReady) {
                    std::cerr << "Motor command ignored; motor UART forwarding is disabled or unavailable: "
                              << command.constData() << '\n';
                    continue;
                }

                const QByteArray wireCommand = command + motorTerminator;
                if (!motorUart.writeBytes(wireCommand)) {
                    std::cerr << "Motor UART write failed or timed out\n";
                    continue;
                }
                std::cout << "MOTOR UART SENT: " << command.constData() << '\n';
            }
        });
    }

    std::cout << "SensorService running\n";
    std::cout << "Receiver: " << receiver.toString().toStdString() << '\n';
    std::cout << "Camera UDP port: " << cameraPort << '\n';
    std::cout << "GPS UDP port: " << gpsPort << '\n';
    std::cout << "Motor command UDP port: " << motorCommandPort
              << (motorUartEnabled ? " (UART forwarding enabled)\n"
                                   : " (UART forwarding disabled)\n");
    std::cout << "Motor UART forwarding: "
              << (motorUartEnabled ? "enabled\n" : "disabled (monitor only)\n");
    std::cout << "GPS data source: "
              << (simulatedGps ? "gps_simulated" : "gps_sensor") << '\n';

    return app.exec();
}
