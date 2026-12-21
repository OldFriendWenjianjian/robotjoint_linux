#include "cansession.h"
#include "fakecanable.h"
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

    void resetChannelRestartsTheAdapterOnce()
    {
        FakeCanable device;
        SlcanBus bus;
        QStringList logs;
        QObject::connect(&bus, &SlcanBus::logMessage, &bus, [&](const QString &m) { logs << m; });
        QVERIFY(!bus.resetChannel()); // closed
        bus.openDevice(&device);
        QTRY_VERIFY_WITH_TIMEOUT(bus.isOpen(), 500);
        logs.clear();
        device.written.clear();
        QVERIFY(bus.resetChannel());
        QCOMPARE(device.written, QByteArray("C\rS6\rO\r"));
        QCOMPARE(logs.size(), 1);
        QVERIFY(bus.isOpen());
    }

    void sendStallResetsTheChannelBeforeFailing()
    {
        FakeCanable device;
        SlcanBus bus;
        QSignalSpy failed(&bus, &SlcanBus::failed);
        bus.openDevice(&device);
        QTRY_VERIFY_WITH_TIMEOUT(bus.isOpen(), 500);
        device.written.clear();
        device.undrained = 24; // the endpoint stops taking bytes
        QTRY_VERIFY_WITH_TIMEOUT(device.written.contains("C\rS6\rO\r"), 2000);
        QVERIFY(failed.isEmpty());
        QVERIFY(bus.isOpen());
        QTRY_COMPARE_WITH_TIMEOUT(failed.size(), 1, 3000);
        QCOMPARE(device.written.count("C\rS6\rO\r"), 1);
        QVERIFY(failed.first().first().toString().contains(QStringLiteral("发送超时")));
    }

    void firstSdoTimeoutResetsTheChannel()
    {
        FakeCanable device;
        JointBus bus;
        bus.attach(device);
        CanSession::ReconnectHooks hooks;
        hooks.openBus = [&](SlcanBus &adapter, const QString &) { return adapter.openDevice(&device); };
        CanSession session;
        session.setReconnectHooks(hooks);
        QStringList logs;
        QObject::connect(&session, &CanSession::logMessage, &session, [&](const QString &m) { logs << m; });
        QSignalSpy errors(&session, &CanSession::linkError);
        QVERIFY(session.open(QStringLiteral("ttyACM1"), 7));
        QVERIFY(waitUntil([&] { return session.fresh() && !session.busy(); }, 3000));
        bool dropped = false;
        bus.joint.drop = [&](const CanFrame &frame) {
            if (dropped || frame.id != 0x587U) return false;
            dropped = true;
            return true;
        };
        QVERIFY(waitUntil([&] { return device.written.contains("C\rS6\rO\r"); }, 3000));
        QVERIFY(waitUntil([&] { return session.fresh() && !session.busy(); }, 3000));
        QCOMPARE(device.written.count("C\rS6\rO\r"), 1);
        QVERIFY(errors.isEmpty());
        QVERIFY(session.isOpen());
        QCOMPARE(logs.filter(QStringLiteral("通道已重置")).size(), 1);
    }

    void reopensTheAdapterAfterLinkLoss()
    {
        FakeCanable first, second;
        JointBus bus;
        QStringList opened;
        QList<CanAdapterRef> lookups;
        CanSession::ReconnectHooks hooks;
        hooks.delayMs = 30;
        // The adapter came back as ttyACM0 with the same USB serial number.
        hooks.find = [&](const CanAdapterRef &previous) {
            lookups << previous;
            const QString serial = QStringLiteral("2090336C3845");
            // First lookup (open): the adapter is listed as ttyACM1. Later: only as ttyACM0.
            return CanAdapterRef{previous.serial.isEmpty() ? previous.port : QStringLiteral("ttyACM0"), serial};
        };
        hooks.openBus = [&](SlcanBus &adapter, const QString &port) {
            opened << port;
            FakeCanable &device = opened.size() == 1 ? first : second;
            bus.lost = false;
            bus.attach(device);
            return adapter.openDevice(&device);
        };
        CanSession session;
        session.setReconnectHooks(hooks);
        QSignalSpy errors(&session, &CanSession::linkError);
        QSignalSpy reconnecting(&session, &CanSession::reconnecting);
        QVERIFY(session.open(QStringLiteral("ttyACM1"), 7));
        QVERIFY(waitUntil([&] { return session.fresh() && !session.busy(); }, 3000));
        bus.lost = true; // 16:33 style blackout: both directions silent, no USB event
        QVERIFY(waitUntil([&] { return !reconnecting.isEmpty(); }, 5000));
        QCOMPARE(reconnecting.first().at(0).toInt(), 1);
        QCOMPARE(reconnecting.first().at(1).toInt(), 5);
        QCOMPARE(errors.size(), 1);
        QVERIFY(waitUntil([&] { return opened.size() == 2 && session.fresh() && !session.busy(); }, 5000));
        QCOMPARE(opened, QStringList({QStringLiteral("ttyACM1"), QStringLiteral("ttyACM0")}));
        QCOMPARE(lookups.last().serial, QStringLiteral("2090336C3845"));
        QCOMPARE(reconnecting.last().at(0).toInt(), 0);
        QCOMPARE(errors.size(), 1);
        QVERIFY(session.isOpen());
        // Reconnecting identifies the node; it never enables, resets a fault or sends a control word.
        QVERIFY(bus.joint.controlwords.isEmpty());
        QCOMPARE(bus.joint.nmt, CanOpen::Nmt::Operational);
    }

    void userDisconnectDoesNotReconnect()
    {
        FakeCanable device;
        JointBus bus;
        int opens = 0;
        CanSession::ReconnectHooks hooks;
        hooks.delayMs = 20;
        hooks.openBus = [&](SlcanBus &adapter, const QString &) { ++opens; bus.attach(device); return adapter.openDevice(&device); };
        CanSession session;
        session.setReconnectHooks(hooks);
        QSignalSpy reconnecting(&session, &CanSession::reconnecting);
        QVERIFY(session.open(QStringLiteral("ttyACM1"), 7));
        QVERIFY(waitUntil([&] { return session.fresh() && !session.busy(); }, 3000));
        session.disconnectPort();
        spin(200);
        QCOMPARE(opens, 1);
        QVERIFY(reconnecting.isEmpty());
        QVERIFY(!session.isOpen());
        // Also while a reconnect is waiting.
        hooks.delayMs = 400;
        session.setReconnectHooks(hooks);
        QVERIFY(session.open(QStringLiteral("ttyACM1"), 7));
        QCOMPARE(opens, 2);
        QVERIFY(waitUntil([&] { return session.fresh() && !session.busy(); }, 3000));
        bus.lost = true;
        QVERIFY(waitUntil([&] { return !reconnecting.isEmpty(); }, 5000));
        session.disconnectPort();
        QCOMPARE(reconnecting.last().at(0).toInt(), 0);
        spin(600);
        QCOMPARE(opens, 2);
        QVERIFY(!session.isOpen());
    }

    void givesUpAfterTheLastAttempt()
    {
        FakeCanable device;
        JointBus bus;
        int opens = 0;
        CanSession::ReconnectHooks hooks;
        hooks.delayMs = 10;
        hooks.attempts = 3;
        hooks.find = [](const CanAdapterRef &) { return CanAdapterRef(); }; // the adapter never comes back
        hooks.openBus = [&](SlcanBus &adapter, const QString &) { ++opens; bus.attach(device); return adapter.openDevice(&device); };
        CanSession session;
        session.setReconnectHooks(hooks);
        QSignalSpy errors(&session, &CanSession::linkError);
        QSignalSpy reconnecting(&session, &CanSession::reconnecting);
        QVERIFY(session.open(QStringLiteral("ttyACM1"), 7));
        QVERIFY(waitUntil([&] { return session.fresh() && !session.busy(); }, 3000));
        bus.lost = true;
        QVERIFY(waitUntil([&] { return errors.size() == 2; }, 6000));
        QCOMPARE(reconnecting.size(), 4); // 1/3, 2/3, 3/3, then the end
        QCOMPARE(reconnecting.at(2).at(0).toInt(), 3);
        QCOMPARE(reconnecting.last().at(0).toInt(), 0);
        QCOMPARE(opens, 1);
        spin(100);
        QCOMPARE(reconnecting.size(), 4);
        QVERIFY(!session.isOpen());
    }

    void refusedDeviceIsNotRetried()
    {
        FakeCanable device;
        JointBus bus;
        bus.joint.version = 0x00010005; // too old: a refusal, not a link fault
        int opens = 0;
        CanSession::ReconnectHooks hooks;
        hooks.delayMs = 10;
        hooks.openBus = [&](SlcanBus &adapter, const QString &) { ++opens; bus.attach(device); return adapter.openDevice(&device); };
        CanSession session;
        session.setReconnectHooks(hooks);
        QSignalSpy errors(&session, &CanSession::linkError);
        QSignalSpy reconnecting(&session, &CanSession::reconnecting);
        QVERIFY(session.open(QStringLiteral("ttyACM1"), 7));
        QVERIFY(waitUntil([&] { return !errors.isEmpty(); }, 3000));
        spin(150);
        QCOMPARE(opens, 1);
        QVERIFY(reconnecting.isEmpty());
    }

    void automaticReconnectStopsRunningMotion()
    {
        FakeCanable first, second;
        JointBus bus;
        QStringList logs;
        int opens = 0;
        CanSession::ReconnectHooks hooks;
        hooks.find = [](const CanAdapterRef &previous) { return previous; }; // not the real USB ports
        hooks.delayMs = 30;
        hooks.openBus = [&](SlcanBus &adapter, const QString &) {
            FakeCanable &device = ++opens == 1 ? first : second;
            bus.lost = false;
            bus.attach(device);
            return adapter.openDevice(&device);
        };
        CanSession session;
        session.setReconnectHooks(hooks);
        QObject::connect(&session, &CanSession::logMessage, &session, [&](const QString &m) { logs << m; });
        QSignalSpy reconnecting(&session, &CanSession::reconnecting);
        QVERIFY(session.open(QStringLiteral("ttyACM1"), 7));
        QVERIFY(waitUntil([&] { return session.fresh() && !session.busy(); }, 3000));
        // Encoder-free speed runs on the node; the session adopts it and keeps it alive.
        bus.joint.ifSpeed = true;
        QVERIFY(waitUntil([&] { return !logs.filter(QStringLiteral("摆臂运动中")).isEmpty(); }, 3000));
        bus.joint.lastSdo = 0;
        bus.lost = true;
        QVERIFY(waitUntil([&] { return !reconnecting.isEmpty(); }, 5000));
        QVERIFY(waitUntil([&] { return opens == 2 && !logs.filter(QStringLiteral("已发送停止")).isEmpty(); }, 5000));
        QVERIFY(waitUntil([&] { return !bus.joint.ifSpeed; }, 3000));
        QVERIFY(bus.joint.console.contains("STOP"));
        QCOMPARE(bus.joint.ifSpeedWatchdogStops, 0); // stopped by the host, not by the 1.5 s timeout
        QVERIFY(waitUntil([&] { return session.fresh() && !session.busy(); }, 3000));
        QCOMPARE(logs.filter(QStringLiteral("摆臂运动中")).size(), 1); // no keepalive restarted
        QVERIFY(bus.joint.controlwords.isEmpty() || bus.joint.controlwords.last() == 0);
    }

    void adapterSerialMustMatchAfterReenumeration()
    {
        SlcanBus::Adapter a, b;
        a.port = QStringLiteral("ttyACM0"); a.serial = QStringLiteral("AAAA");
        b.port = QStringLiteral("ttyACM1"); b.serial = QStringLiteral("BBBB");
        // The remembered adapter came back under another name: followed by its serial.
        auto ref = SlcanBus::matchAdapter({QStringLiteral("ttyACM1"), QStringLiteral("AAAA")}, {a, b});
        QCOMPARE(ref.port, QStringLiteral("ttyACM0"));
        // It is gone: neither the same port name nor the only adapter present is taken over.
        QVERIFY(SlcanBus::matchAdapter({QStringLiteral("ttyACM0"), QStringLiteral("AAAA")}, {b}).port.isEmpty());
        QVERIFY(SlcanBus::matchAdapter({QStringLiteral("ttyACM1"), QStringLiteral("CCCC")}, {a, b}).port.isEmpty());
        // Serial unknown: the port name, then the only adapter.
        QCOMPARE(SlcanBus::matchAdapter({QStringLiteral("ttyACM1"), {}}, {a, b}).serial, QStringLiteral("BBBB"));
        QCOMPARE(SlcanBus::matchAdapter({QStringLiteral("ttyACM7"), {}}, {a}).port, QStringLiteral("ttyACM0"));
        QVERIFY(SlcanBus::matchAdapter({QStringLiteral("ttyACM7"), {}}, {a, b}).port.isEmpty());
    }

    void reconnectToAnotherJointIsRefused()
    {
        FakeCanable first, second;
        JointBus bus;
        int opens = 0;
        CanSession::ReconnectHooks hooks;
        hooks.find = [](const CanAdapterRef &previous) { return previous; }; // not the real USB ports
        hooks.delayMs = 30;
        hooks.openBus = [&](SlcanBus &adapter, const QString &) {
            FakeCanable &device = ++opens == 1 ? first : second;
            bus.lost = false;
            bus.attach(device);
            return adapter.openDevice(&device);
        };
        CanSession session;
        session.setReconnectHooks(hooks);
        QSignalSpy errors(&session, &CanSession::linkError);
        QSignalSpy reconnecting(&session, &CanSession::reconnecting);
        QVERIFY(session.open(QStringLiteral("ttyACM1"), 7));
        QVERIFY(waitUntil([&] { return session.fresh() && !session.busy(); }, 3000));
        bus.lost = true;
        QVERIFY(waitUntil([&] { return !reconnecting.isEmpty(); }, 5000));
        bus.joint.uid = "0011223344556677AABBCCDD"; // a different board answers
        QVERIFY(waitUntil([&] { return errors.size() == 2; }, 5000));
        QVERIFY(errors.last().first().toString().contains(QStringLiteral("不是掉线前的关节")));
        spin(200);
        QCOMPARE(opens, 2); // no further attempts
        QVERIFY(!session.isOpen());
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
