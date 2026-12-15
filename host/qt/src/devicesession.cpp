#include "devicesession.h"

DeviceSession::DeviceSession(QObject *parent) : QObject(parent),m_serial(this),m_can(this)
{
#define FORWARD(source, Class, signal) connect(&source,&Class::signal,this,&DeviceSession::signal)
    FORWARD(m_serial,SerialSession,opened);
    FORWARD(m_serial,SerialSession,readyChanged);
    FORWARD(m_serial,SerialSession,busyChanged);
    FORWARD(m_serial,SerialSession,infoReceived);
    FORWARD(m_serial,SerialSession,telemetryReceived);
    FORWARD(m_serial,SerialSession,parametersReceived);
    FORWARD(m_serial,SerialSession,commandFinished);
    FORWARD(m_serial,SerialSession,logMessage);
    FORWARD(m_serial,SerialSession,linkError);
    FORWARD(m_serial,SerialSession,countersChanged);
    FORWARD(m_can,CanSession,opened);
    FORWARD(m_can,CanSession,readyChanged);
    FORWARD(m_can,CanSession,busyChanged);
    FORWARD(m_can,CanSession,infoReceived);
    FORWARD(m_can,CanSession,telemetryReceived);
    FORWARD(m_can,CanSession,parametersReceived);
    FORWARD(m_can,CanSession,commandFinished);
    FORWARD(m_can,CanSession,logMessage);
    FORWARD(m_can,CanSession,linkError);
    FORWARD(m_can,CanSession,countersChanged);
    FORWARD(m_can,CanSession,reconnecting);
#undef FORWARD
}
bool DeviceSession::openPort(const QString &port,qint32 baud,Transport transport,quint8 node)
{
    disconnectPort(); m_transport=transport;
    return m_serial.openPort(port,baud,transport==Transport::Rs485?
        SerialSession::Transport::Rs485:SerialSession::Transport::TextUart,node);
}
bool DeviceSession::openCan(const QString &port,int node)
{ disconnectPort(); m_transport=Transport::Can; return m_can.open(port,node); }
void DeviceSession::disconnectPort() { if(isCan()) m_can.disconnectPort(); else m_serial.disconnectPort(); }
bool DeviceSession::isOpen() const { return isCan()?m_can.isOpen():m_serial.isOpen(); }
bool DeviceSession::ready() const { return isCan()?m_can.ready():m_serial.ready(); }
bool DeviceSession::busy() const { return isCan()?m_can.busy():m_serial.busy(); }
bool DeviceSession::fresh() const { return isCan()?m_can.fresh():m_serial.fresh(); }
bool DeviceSession::requestCommand(const QByteArray &command)
{ return isCan()?m_can.requestCommand(command):m_serial.requestCommand(command); }
void DeviceSession::requestParameters() { if(isCan()) m_can.requestParameters(); else m_serial.requestParameters(); }
void DeviceSession::emergencyStop() { if(isCan()) m_can.emergencyStop(); else m_serial.emergencyStop(); }
