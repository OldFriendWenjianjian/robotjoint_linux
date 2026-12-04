#pragma once
#include "protocol.h"
#include <QElapsedTimer>
#include <QIODevice>
#include <QObject>
#include <QQueue>
#include <QSerialPort>
#include <QTimer>

class SerialSession : public QObject {
    Q_OBJECT
public:
    enum class Transport { Rs485, TextUart };
    explicit SerialSession(QObject *parent=nullptr);
    bool openPort(const QString &port, qint32 baud, Transport transport, quint8 node);
    // Also permits deterministic tests through a duplex QIODevice.
    void attachDevice(QIODevice *device, Transport transport, quint8 node);
    void disconnectPort();
    bool isOpen() const { return m_device && m_device->isOpen(); }
    bool ready() const { return m_ready; }
    bool busy() const;
    bool fresh() const;
    bool requestCommand(const QByteArray &command);
    void requestParameters();
    void emergencyStop();
    quint64 timeoutCount() const { return m_timeouts; }
signals:
    void opened(bool open);
    void readyChanged(bool ready);
    void busyChanged(bool busy);
    void infoReceived(const JointProtocol::Fields &fields);
    void telemetryReceived(const JointProtocol::Fields &fields);
    void parametersReceived(const JointProtocol::Fields &fields);
    void commandFinished(const QString &command, bool ok, const QString &reply);
    void logMessage(const QString &message);
    void linkError(const QString &message);
    void countersChanged(quint64 timeouts, quint64 badFrames);
private:
    enum class Kind { None, Info, Telemetry, Parameters, Command };
    struct Request { Kind kind=Kind::None; QByteArray text; quint16 seq=0; };
    void tick();
    void readAvailable();
    void consumeReply(const QByteArray &payload, bool framed);
    void start(Request request);
    void complete(const QByteArray &line, bool ok);
    void fail(const QString &reason);
    void resetState();
    void stopAndClose();
    QSerialPort m_port;
    QIODevice *m_device=nullptr;
    QMetaObject::Connection m_readConnection;
    QTimer m_timer;
    QElapsedTimer m_clock;
    JointProtocol::Decoder m_decoder;
    QByteArray m_lines;
    Request m_active;
    QQueue<Request> m_queue;
    Transport m_transport=Transport::Rs485;
    quint8 m_node=1;
    quint16 m_sequence=0;
    qint64 m_sentAt=0, m_nextPoll=0, m_lastTelemetry=-1;
    quint64 m_timeouts=0;
    bool m_ready=false, m_haveInfo=false, m_haveParameters=false, m_closing=false;
    bool m_writeTransaction=false, m_needTelemetry=false, m_needParameters=false, m_localMotion=false;
    bool m_explicitStopPending=false;
};
