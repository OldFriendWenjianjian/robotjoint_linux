#include "cansession.h"
#include "fakejoint.h"
#include "slcanbus.h"
#include "testwait.h"

#include <QSignalSpy>
#include <QSocketNotifier>
#include <QtTest>
#include <cstring>
#include <functional>

#ifdef Q_OS_UNIX
#include <cerrno>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>
#endif

namespace {
const QByteArray Version = "16e7497-dirty github.com/normaldotcom/canable2.git";

CanFrame frame(quint32 id, const QByteArray &data, bool extended = false)
{
    CanFrame result;
    result.id = id;
    result.data = data;
    result.extended = extended;
    return result;
}

bool same(const CanFrame &a, const CanFrame &b)
{
    return a.id == b.id && a.data == b.data && a.extended == b.extended;
}

// Simulates the CANable2 USB CDC endpoint: commands are silent, only V answers.
class FakeCanable final : public QIODevice {
public:
    FakeCanable() { open(ReadWrite | Unbuffered); }
    QByteArray written;
    bool answerVersion = true;
    void inject(const QByteArray &bytes) { m_incoming += bytes; emit readyRead(); }
    bool isSequential() const override { return true; }
    qint64 bytesAvailable() const override { return m_incoming.size() + QIODevice::bytesAvailable(); }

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
        if (answerVersion && bytes.contains("V\r"))
            QTimer::singleShot(0, this, [this] { inject(Version + '\r'); });
        return size;
    }

private:
    QByteArray m_incoming;
};

#ifdef Q_OS_UNIX
// A pseudo terminal stands in for /dev/ttyACM*, so QSerialPort runs its real open path.
class PtyCanable {
public:
    QByteArray received;
    QString slave;
    bool answerVersion = true;
    std::function<void(const QByteArray &line)> onLine;

    bool start()
    {
        m_master = posix_openpt(O_RDWR | O_NOCTTY);
        if (m_master < 0 || grantpt(m_master) != 0 || unlockpt(m_master) != 0) return false;
        slave = QString::fromLocal8Bit(ptsname(m_master));
        fcntl(m_master, F_SETFL, fcntl(m_master, F_GETFL) | O_NONBLOCK);
        m_notifier = new QSocketNotifier(qintptr(m_master), QSocketNotifier::Read);
        QObject::connect(m_notifier, &QSocketNotifier::activated, m_notifier, [this] { readMaster(); });
        return true;
    }
    void reply(const QByteArray &bytes)
    {
        if (m_master >= 0 && ::write(m_master, bytes.constData(), size_t(bytes.size())) != bytes.size())
            qWarning("pty write incomplete");
    }
    void unplug()
    {
        delete m_notifier;
        m_notifier = nullptr;
        if (m_master >= 0) ::close(m_master);
        m_master = -1;
    }
    ~PtyCanable() { unplug(); }

private:
    void readMaster()
    {
        char buffer[512];
        for (;;) {
            const auto n = ::read(m_master, buffer, sizeof buffer);
            if (n <= 0) {
                if (n < 0 && errno != EAGAIN && m_notifier) m_notifier->setEnabled(false);
                break;
            }
            received += QByteArray(buffer, int(n));
            m_pending += QByteArray(buffer, int(n));
        }
        qsizetype end;
        while ((end = m_pending.indexOf('\r')) >= 0) {
            const auto line = m_pending.left(end);
            m_pending.remove(0, end + 1);
            if (line == "V" && answerVersion) reply(Version + '\r');
            else if (onLine && !line.isEmpty()) onLine(line);
        }
    }
    int m_master = -1;
    QSocketNotifier *m_notifier = nullptr;
    QByteArray m_pending;
};
#endif
}

class SlcanBusTests final : public QObject {
    Q_OBJECT
private slots:
    void encodesClassicFrames_data()
    {
        QTest::addColumn<quint32>("id");
        QTest::addColumn<QByteArray>("data");
        QTest::addColumn<bool>("extended");
        QTest::addColumn<QByteArray>("line");
        QTest::newRow("sdo-read") << 0x607U << QByteArray::fromHex("4018100200000000") << false
                                  << QByteArray("t60784018100200000000\r");
        QTest::newRow("nmt-stop") << 0U << QByteArray::fromHex("0207") << false << QByteArray("t00020207\r");
        QTest::newRow("rpdo1") << 0x207U << QByteArray::fromHex("0F000110270000") << false
                               << QByteArray("t20770F000110270000\r");
        QTest::newRow("heartbeat") << 0x7FFU << QByteArray::fromHex("05") << false << QByteArray("t7FF105\r");
        QTest::newRow("empty") << 0x80U << QByteArray() << false << QByteArray("t0800\r");
        QTest::newRow("extended-empty") << 0x1U << QByteArray() << true << QByteArray("T000000010\r");
        QTest::newRow("extended-8") << 0x1FFFFFFFU << QByteArray(8, char(0x5a)) << true
                                    << QByteArray("T1FFFFFFF85A5A5A5A5A5A5A5A\r");
    }
    void encodesClassicFrames()
    {
        QFETCH(quint32, id);
        QFETCH(QByteArray, data);
        QFETCH(bool, extended);
        QFETCH(QByteArray, line);
        const auto source = frame(id, data, extended);
        QCOMPARE(SlcanBus::encode(source), line);
        CanFrame decoded;
        QVERIFY(SlcanBus::decode(line.chopped(1), &decoded));
        QVERIFY(same(decoded, source));
    }

    void rejectsInvalidAndFdFrames()
    {
        QVERIFY(SlcanBus::encode(frame(0x800, {})).isEmpty());
        QVERIFY(SlcanBus::encode(frame(0x20000000, {}, true)).isEmpty());
        QVERIFY(SlcanBus::encode(frame(0x1, QByteArray(9, 0))).isEmpty());
        QVERIFY(SlcanBus::encode(frame(0x1, QByteArray(12, 0))).isEmpty());
        for (const auto &line : {QByteArray("t70117"), QByteArray("t70117FF"), QByteArray("t7011ZZ"),
                                 QByteArray("r7010"), QByteArray("t7019000000000000000000"),
                                 QByteArray("T7011"), QByteArray("d1239AB"), QByteArray("d1231AB"),
                                 QByteArray("b7FF101"), QByteArray("B18FF03070"), QByteArray("D000000010"),
                                 QByteArray(""), QByteArray("b158aa7 github.com/normaldotcom/canable2.git"), Version})
            QVERIFY2(!SlcanBus::decode(line, nullptr), line.constData());
        CanFrame lower;
        QVERIFY(SlcanBus::decode("t70117f", &lower));
        QCOMPARE(lower.data, QByteArray::fromHex("7f"));
    }

    void openProbesVersionThenConfiguresClassicCan()
    {
        FakeCanable device;
        SlcanBus bus;
        QSignalSpy opened(&bus, &SlcanBus::opened);
        QSignalSpy frames(&bus, &SlcanBus::frameReceived);
        QVERIFY(bus.openDevice(&device));
        QCOMPARE(device.written, QByteArray("\r\r\rC\rV\r"));
        QVERIFY(!bus.isOpen());
        QVERIFY(!bus.send(frame(0x607, QByteArray(8, 0))));
        // A frame left over from an earlier session is not mistaken for the version reply.
        device.inject("t70117F\r");
        QVERIFY(opened.isEmpty());
        QTRY_COMPARE_WITH_TIMEOUT(opened.size(), 1, 500);
        QCOMPARE(device.written, QByteArray("\r\r\rC\rV\rS6\rO\r"));
        QCOMPARE(bus.version(), QString::fromLatin1(Version));
        QVERIFY(bus.isOpen());
        QVERIFY(frames.isEmpty());
    }

    void receivesSplitLines()
    {
        FakeCanable device;
        SlcanBus bus;
        QSignalSpy frames(&bus, &SlcanBus::frameReceived);
        bus.openDevice(&device);
        QTRY_VERIFY_WITH_TIMEOUT(bus.isOpen(), 500);
        const auto tpdo = frame(0x187, QByteArray::fromHex("3756011027000000").left(7));
        const auto stream = QByteArray("t70117F\r") + SlcanBus::encode(tpdo) + "\a" + "d1231AB\r" + "\n";
        device.inject(stream.left(5));
        QCOMPARE(frames.size(), 0);
        device.inject(stream.mid(5, 10));
        QCOMPARE(frames.size(), 1);
        device.inject(stream.mid(15));
        QCOMPARE(frames.size(), 2);
        QVERIFY(same(frames.at(0).first().value<CanFrame>(), frame(0x701, QByteArray::fromHex("7f"))));
        QVERIFY(same(frames.at(1).first().value<CanFrame>(), tpdo));
        QVERIFY(bus.isOpen());
    }

    void sendWritesOneLinePerFrame()
    {
        FakeCanable device;
        SlcanBus bus;
        bus.openDevice(&device);
        QTRY_VERIFY_WITH_TIMEOUT(bus.isOpen(), 500);
        device.written.clear();
        QVERIFY(bus.send(frame(0x607, QByteArray::fromHex("4018100200000000"))));
        QVERIFY(bus.send(frame(0x307, QByteArray(6, 0))));
        QVERIFY(!bus.send(frame(0x607, QByteArray(9, 0))));
        QCOMPARE(device.written, QByteArray("t60784018100200000000\rt3076000000000000\r"));
        QSignalSpy closed(&bus, &SlcanBus::closed);
        bus.close();
        QCOMPARE(closed.size(), 1);
        QVERIFY(device.written.endsWith("\rC\r"));
        QVERIFY(!bus.send(frame(0x607, QByteArray(8, 0))));
        bus.close();
        QCOMPARE(closed.size(), 1);
    }

    void silentAdapterFailsWithoutConfiguring()
    {
        FakeCanable device;
        device.answerVersion = false;
        SlcanBus bus;
        QSignalSpy failed(&bus, &SlcanBus::failed);
        QSignalSpy opened(&bus, &SlcanBus::opened);
        bus.openDevice(&device);
        QTRY_COMPARE_WITH_TIMEOUT(failed.size(), 1, 1500);
        QVERIFY(opened.isEmpty());
        QVERIFY(!bus.isOpen());
        QVERIFY(!device.written.contains("O\r"));
    }

    void missingPortReportsFailure()
    {
        SlcanBus bus;
        QSignalSpy failed(&bus, &SlcanBus::failed);
        QVERIFY(!bus.open(QStringLiteral("/dev/ttyJointConsoleMissing")));
        QCOMPARE(failed.size(), 1);
        QVERIFY(!bus.isOpen());
    }

#ifdef Q_OS_UNIX
    void serialPortOpenFlow()
    {
        PtyCanable pty;
        QVERIFY(pty.start());
        SlcanBus bus;
        QSignalSpy frames(&bus, &SlcanBus::frameReceived);
        QSignalSpy failed(&bus, &SlcanBus::failed);
        QVERIFY(bus.open(pty.slave));
        QTRY_VERIFY_WITH_TIMEOUT(bus.isOpen(), 1000);
        QTRY_VERIFY_WITH_TIMEOUT(pty.received.endsWith("V\rS6\rO\r"), 1000);
        pty.reply("t7071" "05" "\r");
        QTRY_COMPARE_WITH_TIMEOUT(frames.size(), 1, 1000);
        QVERIFY(same(frames.first().first().value<CanFrame>(), frame(0x707, QByteArray::fromHex("05"))));
        QVERIFY(bus.send(frame(0x0, QByteArray::fromHex("0207"))));
        QTRY_VERIFY_WITH_TIMEOUT(pty.received.endsWith("t00020207\r"), 1000);
        bus.close();
        QTRY_VERIFY_WITH_TIMEOUT(pty.received.endsWith("C\r"), 1000);
        QVERIFY(failed.isEmpty());
    }

    void unpluggedAdapterFails()
    {
        PtyCanable pty;
        QVERIFY(pty.start());
        SlcanBus bus;
        QSignalSpy failed(&bus, &SlcanBus::failed);
        bus.open(pty.slave);
        QTRY_VERIFY_WITH_TIMEOUT(bus.isOpen(), 1000);
        pty.unplug();
        QTRY_COMPARE_WITH_TIMEOUT(failed.size(), 1, 2000);
        QVERIFY(!bus.isOpen());
    }

    void canSessionConnectsThroughAdapter()
    {
        PtyCanable pty;
        QVERIFY(pty.start());
        FakeJoint joint;
        QElapsedTimer clock;
        clock.start();
        QList<CanFrame> requests;
        joint.out = [&](const CanFrame &reply) { pty.reply(SlcanBus::encode(reply)); };
        pty.onLine = [&](const QByteArray &line) {
            CanFrame request;
            if (!SlcanBus::decode(line, &request)) return;
            requests.append(request);
            joint.advance(clock.elapsed());
            joint.receive(request);
        };
        QTimer pump;
        QObject::connect(&pump, &QTimer::timeout, &pump, [&] { joint.advance(clock.elapsed()); });
        pump.start(1);
        CanSession session;
        QSignalSpy info(&session, &CanSession::infoReceived);
        QSignalSpy errors(&session, &CanSession::linkError);
        QVERIFY(session.open(pty.slave, 7));
        QVERIFY(waitUntil([&] { return session.fresh() && !session.busy(); }, 5000));
        QVERIFY(errors.isEmpty());
        QCOMPARE(info.size(), 1);
        QCOMPARE(info.first().first().value<JointProtocol::Fields>().value("CANID"), QStringLiteral("7"));
        QCOMPARE(joint.nmt, CanOpen::Nmt::Operational);
        QVERIFY(joint.controlwords.isEmpty());
        for (const auto &request : requests) {
            QVERIFY(!request.extended);
            QVERIFY(request.id == 0 || request.id == 0x607U);
        }
        session.disconnectPort();
        QTRY_VERIFY_WITH_TIMEOUT(pty.received.endsWith("C\r"), 1000);
        QVERIFY(!session.isOpen());
    }

    void oldFirmwareIsRejectedThroughAdapter()
    {
        PtyCanable pty;
        QVERIFY(pty.start());
        FakeJoint joint;
        joint.version = 0x00010005;
        joint.out = [&](const CanFrame &reply) { pty.reply(SlcanBus::encode(reply)); };
        pty.onLine = [&](const QByteArray &line) {
            CanFrame request;
            if (SlcanBus::decode(line, &request)) joint.receive(request);
        };
        CanSession session;
        QSignalSpy errors(&session, &CanSession::linkError);
        QVERIFY(session.open(pty.slave, 7));
        QTRY_COMPARE_WITH_TIMEOUT(errors.size(), 1, 3000);
        QVERIFY(errors.first().first().toString().contains(QStringLiteral("请升级固件")));
        QVERIFY(!session.isOpen());
        QCOMPARE(joint.nmt, CanOpen::Nmt::PreOperationalState);
        QTRY_VERIFY_WITH_TIMEOUT(pty.received.endsWith("C\r"), 1000);
    }
#endif
};

QTEST_GUILESS_MAIN(SlcanBusTests)
#include "tst_slcanbus.moc"
