#pragma once

#include "canframe.h"

#include <QElapsedTimer>
#include <QList>
#include <QObject>
#include <QSerialPort>
#include <QTimer>

class QSerialPortInfo;

// CANable2 (canable2-fw, USB CDC) driven with the slcan text protocol:
// classic CAN 2.0 at 500 kbit/s (S6), t/T frames only.
class SlcanBus final : public QObject {
    Q_OBJECT
public:
    struct Adapter {
        QString port;
        QString name;
        QString description;
        int channels = 1;
    };

    explicit SlcanBus(QObject *parent = nullptr);
    ~SlcanBus() override;

    static bool isAdapter(const QSerialPortInfo &info);
    static QList<Adapter> adapters();
    // One slcan command including the trailing CR; empty for an invalid frame.
    static QByteArray encode(const CanFrame &frame);
    // A received slcan line without CR. Remote, CAN FD and malformed lines are rejected.
    static bool decode(const QByteArray &line, CanFrame *frame);

    bool isOpen() const { return m_state == State::Open; }
    QString version() const { return m_version; }
    // Success means the port opened and the probe started; opened()/failed() report the result.
    bool open(const QString &portName);
    // Deterministic injection for tests. The device must already be open and stays owned by the caller.
    bool openDevice(QIODevice *device);
    void close();
    // Success means the frame was queued to the adapter.
    bool send(const CanFrame &frame);

signals:
    void opened();
    void closed();
    void frameReceived(const CanFrame &frame);
    void failed(const QString &message);
    void logMessage(const QString &message);

private:
    enum class State { Closed, Probing, Open };
    void begin(QIODevice *device);
    void readAvailable();
    void handleLine(const QByteArray &line);
    void checkDrain();
    bool write(const QByteArray &bytes);
    void fail(const QString &message);
    void release(bool sendClose);

    QSerialPort m_port;
    QIODevice *m_device = nullptr;
    QList<QMetaObject::Connection> m_connections;
    QTimer m_probeTimer;
    QTimer m_drainTimer;
    QElapsedTimer m_stall;
    QByteArray m_input;
    QString m_version;
    QString m_portName;
    State m_state = State::Closed;
};
