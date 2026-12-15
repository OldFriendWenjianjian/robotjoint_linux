#pragma once

#include "serialsession.h"
#include "cansession.h"

class DeviceSession final : public QObject {
    Q_OBJECT
public:
    enum class Transport { Can, Rs485, TextUart };
    explicit DeviceSession(QObject *parent=nullptr);
    bool openPort(const QString &port,qint32 baud,Transport transport,quint8 node);
    bool openCan(const QString &port,int node);
    void disconnectPort();
    bool isOpen() const;
    bool ready() const;
    bool busy() const;
    bool fresh() const;
    bool requestCommand(const QByteArray &command);
    void requestParameters();
    void emergencyStop();
    bool isCan() const { return m_transport==Transport::Can; }
signals:
    void opened(bool open);
    void readyChanged(bool ready);
    void busyChanged(bool busy);
    void infoReceived(const JointProtocol::Fields &fields);
    void telemetryReceived(const JointProtocol::Fields &fields);
    void parametersReceived(const JointProtocol::Fields &fields);
    void commandFinished(const QString &command,bool ok,const QString &reply);
    void logMessage(const QString &message);
    void linkError(const QString &message);
    void countersChanged(quint64 timeouts,quint64 badFrames);
    void reconnecting(int attempt,int total);
private:
    SerialSession m_serial;
    CanSession m_can;
    Transport m_transport=Transport::TextUart;
};
