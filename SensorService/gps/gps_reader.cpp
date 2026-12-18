#include "gps_reader.hpp"

#include <QDateTime>

GpsReader::GpsReader(QObject *parent)
    : QObject(parent)
{
    connect(&uart_, &UartReader::bytesReceived,
            this, &GpsReader::processBytes);
    connect(&uart_, &UartReader::deviceConnected,
            this, &GpsReader::deviceConnected);
    connect(&uart_, &UartReader::deviceDisconnected, this,
            [this](const QString &device) {
        latestFix_ = {};
        lastFixMs_ = -1;
        lineBuffer_.clear();
        emit deviceDisconnected(device);
    });
    connect(&uart_, &UartReader::errorMessage,
            this, &GpsReader::errorMessage);
}

void GpsReader::start(const QString &device, int baud)
{
    uart_.start(device, baud, QIODevice::ReadOnly);
}

void GpsReader::stop()
{
    uart_.stop();
    latestFix_ = {};
    lastFixMs_ = -1;
    lineBuffer_.clear();
}

bool GpsReader::latestFreshFix(Protocol::GpsFix &fix, qint64 nowMs,
                               qint64 maximumAgeMs) const
{
    if (!latestFix_.valid || lastFixMs_ <= 0 || nowMs < lastFixMs_ ||
        nowMs - lastFixMs_ > maximumAgeMs)
        return false;
    fix = latestFix_;
    return true;
}

void GpsReader::processBytes(const QByteArray &bytes)
{
    lineBuffer_ += bytes;
    while (lineBuffer_.contains('\n')) {
        const int end = lineBuffer_.indexOf('\n');
        const QByteArray line = lineBuffer_.left(end).trimmed();
        lineBuffer_.remove(0, end + 1);
        if (line.isEmpty())
            continue;

        const QString text = QString::fromLatin1(line);
        emit nmeaLineReceived(text);
        Protocol::GpsFix fix;
        if (Protocol::parseNmea(line.toStdString(), fix) && fix.valid) {
            latestFix_ = fix;
            lastFixMs_ = QDateTime::currentMSecsSinceEpoch();
        } else {
            emit errorMessage(QStringLiteral("Rejected GPS NMEA sentence or checksum"));
        }
    }
}
