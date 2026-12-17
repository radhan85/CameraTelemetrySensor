#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>

#include <cassert>
#include <iostream>

int main()
{
    const char *path = SENSOR_CONFIG_PATH;
    QFile file(path);
    assert(file.exists());
    assert(file.open(QIODevice::ReadOnly));

    const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
    assert(document.isObject());
    const QJsonObject config = document.object();

    assert(config.value("receiver_ip").toString() == "127.0.0.1");
    assert(config.value("camera_port").toInt() == 5004);
    assert(config.value("gps_port").toInt() == 5005);
    assert(config.value("motor_command_port").toInt() == 5006);
    assert(config.value("motor_ack_port").toInt() == 5007);
    assert(config.value("camera_width").toInt() == 640);
    assert(config.value("camera_height").toInt() == 480);
    assert(config.value("camera_fps").toInt() == 30);
    assert(config.value("gps_simulated").toBool());
    assert(!config.value("motor_commands_enabled").toBool());
    assert(config.value("motor_simulation_enabled").toBool());

    std::cout << "Configuration tests passed\n";
    return 0;
}
