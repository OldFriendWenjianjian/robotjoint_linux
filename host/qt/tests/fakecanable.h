#pragma once

#include "canframe.h"
#include "fakejoint.h"
#include "slcanbus.h"

#include <QElapsedTimer>
#include <QHash>
#include <QIODevice>
#include <QTimer>
#include <cstring>
#include <functional>

namespace {
const QByteArray Version = "16e7497-dirty github.com/normaldotcom/canable2.git";

// Simulates the CANable2 USB CDC endpoint: commands are silent, only V answers.
class FakeCanable : public QIODevice {
public:
    FakeCanable() { open(ReadWrite | Unbuffered); }
    QByteArray written;
    bool answerVersion = true;
    qint64 undrained = 0; // bytes the USB endpoint has not taken yet
    std::function<void(const QByteArray &)> onWrite;
    void inject(const QByteArray &bytes) { m_incoming += bytes; emit readyRead(); }
    bool isSequential() const override { return true; }
    qint64 bytesAvailable() const override { return m_incoming.size() + QIODevice::bytesAvailable(); }
    qint64 bytesToWrite() const override { return undrained + QIODevice::bytesToWrite(); }

protected:
    qint64 readData(char *data, qint64 size) override
    {
        const auto n = qMin(size, qint64(m_incoming.size()));
        std::memcpy(data, m_incoming.constData(), size_t(n));
        m_incoming.remove(0, n);
        return n;
    }
    qint64 writeData(const char *data, qint64 size) override
    {
        const QByteArray bytes(data, size);
        written += bytes;
        if (onWrite) onWrite(bytes);
        if (answerVersion && bytes.contains("V\r"))
            QTimer::singleShot(0, this, [this] { inject(Version + '\r'); });
        return size;
    }

private:
    QByteArray m_incoming;
};

// A FakeJoint at the far end of the CAN bus. Only the adapter attached last reaches it.
class JointBus {
public:
    FakeJoint joint;
    bool lost = false; // the link is dead in both directions, the adapters stay open
    QTimer pump;
    JointBus()
    {
        m_clock.start();
        // Both directions hop through the event loop, like the USB endpoint does.
        joint.out = [this](const CanFrame &reply) {
            QTimer::singleShot(0, &pump, [this, reply] {
                if (!lost && m_active) m_active->inject(SlcanBus::encode(reply));
            });
        };
        QObject::connect(&pump, &QTimer::timeout, &pump, [this] { joint.advance(m_clock.elapsed()); });
        pump.start(1);
    }
    void attach(FakeCanable &device)
    {
        m_active = &device;
        device.onWrite = [this, &device](const QByteArray &bytes) {
            auto &pending = m_pending[&device];
            pending += bytes;
            QTimer::singleShot(0, &pump, [this, &device] {
                auto &lines = m_pending[&device];
                qsizetype end;
                while ((end = lines.indexOf('\r')) >= 0) {
                    const auto line = lines.left(end);
                    lines.remove(0, end + 1);
                    CanFrame request;
                    if (&device != m_active || lost || !SlcanBus::decode(line, &request)) continue;
                    joint.advance(m_clock.elapsed());
                    joint.receive(request);
                }
            });
        };
    }

private:
    QElapsedTimer m_clock;
    FakeCanable *m_active = nullptr;
    QHash<FakeCanable *, QByteArray> m_pending;
};

}
