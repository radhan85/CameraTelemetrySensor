#pragma once

#include <QByteArray>
#include <QIODevice>
#include <QObject>
#include <QSerialPort>
#include <QTimer>

class UartReader final : public QObject {
    Q_OBJECT

public:
    explicit UartReader(QObject *parent = nullptr);

    void start(const QString &device, int baud,
               QIODevice::OpenMode mode = QIODevice::ReadOnly);
    void stop();

    bool isOpen() const;
    bool writeBytes(const QByteArray &bytes);

signals:
    void bytesReceived(const QByteArray &bytes);
    void deviceConnected(const QString &device);
    void deviceDisconnected(const QString &device);
    void errorMessage(const QString &message);

private:
    void tryOpen();

    QSerialPort serial_;
    QTimer reconnectTimer_;
    QString device_;
    int baud_ = 0;
    QIODevice::OpenMode mode_ = QIODevice::ReadOnly;
    bool running_ = false;
    bool unavailableReported_ = false;
};
