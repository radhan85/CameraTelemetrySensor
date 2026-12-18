#pragma once

#include "../uart/uart_reader.hpp"
#include "protocol/GpsNmea.h"

#include <QObject>
#include <QString>

class GpsReader final : public QObject {
    Q_OBJECT

public:
    explicit GpsReader(QObject *parent = nullptr);

    void start(const QString &device, int baud);
    void stop();
    bool latestFreshFix(Protocol::GpsFix &fix, qint64 nowMs,
                        qint64 maximumAgeMs = 5000) const;

signals:
    void nmeaLineReceived(const QString &line);
    void deviceConnected(const QString &device);
    void deviceDisconnected(const QString &device);
    void errorMessage(const QString &message);

private:
    void processBytes(const QByteArray &bytes);

    UartReader uart_;
    QByteArray lineBuffer_;
    Protocol::GpsFix latestFix_;
    qint64 lastFixMs_ = -1;
};
