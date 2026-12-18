#include "uart_reader.hpp"

#include <QFile>

UartReader::UartReader(QObject *parent)
    : QObject(parent)
{
    reconnectTimer_.setInterval(2000);
    connect(&reconnectTimer_, &QTimer::timeout,
            this, &UartReader::tryOpen);
    connect(&serial_, &QSerialPort::readyRead, this, [this]() {
        emit bytesReceived(serial_.readAll());
    });
    connect(&serial_, &QSerialPort::errorOccurred, this,
            [this](QSerialPort::SerialPortError error) {
        if (error == QSerialPort::NoError)
            return;

        emit errorMessage(serial_.errorString());
        if (serial_.isOpen()) {
            serial_.close();
            emit deviceDisconnected(device_);
        }
        unavailableReported_ = true;
    });
}

void UartReader::start(const QString &device, int baud,
                       QIODevice::OpenMode mode)
{
    stop();
    device_ = device;
    baud_ = baud;
    mode_ = mode;
    running_ = true;
    reconnectTimer_.start();
    tryOpen();
}

void UartReader::stop()
{
    reconnectTimer_.stop();
    running_ = false;
    if (serial_.isOpen()) {
        serial_.close();
        emit deviceDisconnected(device_);
    }
}

bool UartReader::isOpen() const
{
    return serial_.isOpen();
}

bool UartReader::writeBytes(const QByteArray &bytes)
{
    if (!serial_.isOpen() || !serial_.isWritable() || bytes.isEmpty())
        return false;

    if (serial_.write(bytes) != bytes.size())
        return false;
    return serial_.waitForBytesWritten(250);
}

void UartReader::tryOpen()
{
    if (!running_)
        return;

    if (serial_.isOpen() && !QFile::exists(device_)) {
        serial_.close();
        emit deviceDisconnected(device_);
        unavailableReported_ = false;
    }
    if (serial_.isOpen())
        return;

    if (device_.isEmpty() || baud_ <= 0 || !QFile::exists(device_)) {
        if (!unavailableReported_) {
            emit errorMessage(device_.isEmpty()
                ? QStringLiteral("Serial device path is empty")
                : QStringLiteral("Serial device unavailable: %1").arg(device_));
            unavailableReported_ = true;
        }
        return;
    }

    serial_.setPortName(device_);
    serial_.setBaudRate(baud_);
    serial_.setDataBits(QSerialPort::Data8);
    serial_.setParity(QSerialPort::NoParity);
    serial_.setStopBits(QSerialPort::OneStop);
    serial_.setFlowControl(QSerialPort::NoFlowControl);
    if (serial_.open(mode_)) {
        unavailableReported_ = false;
        emit deviceConnected(device_);
    } else if (!unavailableReported_) {
        emit errorMessage(serial_.errorString());
        unavailableReported_ = true;
    }
}
