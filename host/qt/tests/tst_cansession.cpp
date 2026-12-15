#include "cansession.h"
#include "fakejoint.h"
#include "testwait.h"

#include <QSignalSpy>
#include <QtTest>

using CanOpen::sdo;
using State = FakeJoint::State;

namespace {
// The host session and the simulated joint exchange frames through queued
// delivery in both directions, like a USB adapter. Real time drives both sides.
struct Bench {
    FakeJoint joint;
    QElapsedTimer clock;
    QList<CanFrame> sent;
    int closes = 0;
    QTimer pump;
    CanSession session; // destroyed first, so its close-time frames are still recorded

    explicit Bench(const std::function<void(FakeJoint &)> &setup = {})
    {
        clock.start();
        if (qEnvironmentVariableIsSet("JOINT_TEST_LOG"))
            QObject::connect(&session, &CanSession::logMessage, &pump, [this](const QString &message) {
                qInfo().noquote() << clock.elapsed() << message;
            });
        if (setup) setup(joint);
        joint.out = [this](const CanFrame &frame) {
            QTimer::singleShot(0, &pump, [this, frame] { session.receiveFrame(frame); });
        };
        joint.start();
        pump.setInterval(1);
        QObject::connect(&pump, &QTimer::timeout, &pump, [this] { joint.advance(clock.elapsed()); });
        pump.start();
        session.attachTransport([this](const CanFrame &frame) {
            sent.append(frame);
            QTimer::singleShot(0, &pump, [this, frame] {
                joint.advance(clock.elapsed());
                joint.receive(frame);
            });
            return true;
        }, [this] { ++closes; }, joint.node);
    }
    bool idle(int ms = 3000)
    {
        return waitUntil([this] { return session.fresh() && !session.busy(); }, ms);
    }
    // Sends one command once the previous readback is complete, waits for its result
    // and for the readback that follows it (every frame of the command has arrived by then).
    bool command(const QByteArray &text, QSignalSpy &finished, int ms = 3000)
    {
        const auto before = finished.size();
        if (!idle(ms) || !session.requestCommand(text)) return false;
        return waitUntil([&] { return finished.size() > before; }, ms) && idle(ms);
    }
    int count(quint32 id, qsizetype from = 0) const
    {
        int n = 0;
        for (qsizetype i = from; i < sent.size(); ++i) n += sent.at(i).id == id;
        return n;
    }
    qsizetype find(quint32 id, const QByteArray &data, qsizetype from = 0) const
    {
        for (qsizetype i = from; i < sent.size(); ++i)
            if (sent.at(i).id == id && sent.at(i).data == data) return i;
        return -1;
    }
};

QByteArray reply(const QSignalSpy &finished) { return finished.last().at(2).toString().toLatin1(); }
bool succeeded(const QSignalSpy &finished) { return finished.last().at(1).toBool(); }
JointProtocol::Fields fields(const QSignalSpy &spy) { return spy.last().first().value<JointProtocol::Fields>(); }
}

class CanSessionTests final : public QObject {
    Q_OBJECT
private slots:
    void unitConversions();
    void statuswordStates_data();
    void statuswordStates();
    void handshakeIsReadOnly();
    void incompatibleNodeIsRejected_data();
    void incompatibleNodeIsRejected();
    void speedEnablesThroughStateMachine();
    void calibrationIsAwaited();
    void positionUsesSetpointHandshake();
    void unconfirmedModelIsNotEnabled();
    void refusedEnableLeavesDriveDisabled();
    void textCommandsUseDomainObject();
    void lostSdoRepliesAreRetried();
    void firmwareCanCountersAreLogged();
    void lostSegmentReplyIsRepeated();
    void silentNodeIsDetected();
    void stoppedNodeIsIdentified();
    void stopIsImmediateAndConfirmed();
    void stopFallsBackToNmtStop();
    void stopPreemptsDomainTransfer();
    void faultResetUsesRisingEdge();
    void closeDisablesOnlyOwnMotion();
    void armMotionIsKeptAliveAndStopped();
    void armSwingIsKeptAliveUntilStopped();
    void encoderFreeSpeedIsKeptAliveUntilStopped();
    void armStopFallsBackToNmtStop();
    void armStopCoversCommandInFlight();
    void rebootRestartsNode();
    void malformedFramesAreCounted();
    void invalidNodeNeverSends_data();
    void invalidNodeNeverSends();
};

void CanSessionTests::unitConversions()
{
    using namespace CanOpen;
    QCOMPARE(countsToMillidegrees(16384, 36), qint64(10000));
    QCOMPARE(countsToMillidegrees(16384, 6), qint64(60000));
    QCOMPARE(countsToMillidegrees(-16384, 6), qint64(-60000));
    QCOMPARE(countsToMillidegrees(1, 36), qint64(1));   // 0.61 mdeg
    QCOMPARE(countsToMillidegrees(-1, 6), qint64(-4));  // -3.66 mdeg
    QCOMPARE(millidegreesToCounts(10000, 36), qint64(16384));
    QCOMPARE(millidegreesToCounts(1, 36), qint64(2));   // 1.64 counts
    QCOMPARE(millidegreesToCounts(-60000, 6), qint64(-16384));
    QCOMPARE(rpmToMillidegreesPerSecond(100, 36), qint64(16667));
    QCOMPARE(rpmToMillidegreesPerSecond(-100, 36), qint64(-16667));
    QCOMPARE(rpmToMillidegreesPerSecond(2500, 6), qint64(2500000));
    QCOMPARE(millidegreesPerSecondToMilliRpm(16667, 36), qint64(100002));
    QCOMPARE(millidegreesPerSecondToMilliRpm(-2500000, 6), qint64(-2500000));
    // Gear 6: one count is 3.66 mdeg, so motor counts survive the PDO unit exactly.
    for (qint64 counts = -50000; counts <= 50000; counts += 7)
        QCOMPARE(millidegreesToCounts(countsToMillidegrees(counts, 6), 6), counts);
    // Gear 36: one count is 0.61 mdeg, the round trip is within one count.
    for (qint64 counts = -50000; counts <= 50000; counts += 7)
        QVERIFY(std::llabs(millidegreesToCounts(countsToMillidegrees(counts, 36), 36) - counts) <= 1);
    QVERIFY(fitsInt32(2147483647LL));
    QVERIFY(!fitsInt32(2147483648LL));
    QVERIFY(!fitsInt32(countsToMillidegrees(1000000000, 6)));
    QVERIFY(fitsInt32(countsToMillidegrees(1000000000, 36)));
}

void CanSessionTests::statuswordStates_data()
{
    QTest::addColumn<int>("word");
    QTest::addColumn<int>("state");
    QTest::newRow("not-ready") << 0x0000 << int(CanOpen::DriveState::NotReady);
    QTest::newRow("switch-on-disabled") << 0x0250 << int(CanOpen::DriveState::SwitchOnDisabled);
    QTest::newRow("confirmed-disabled") << 0x4250 << int(CanOpen::DriveState::SwitchOnDisabled);
    QTest::newRow("ready") << 0x4231 << int(CanOpen::DriveState::ReadyToSwitchOn);
    QTest::newRow("calibrating") << 0xC233 << int(CanOpen::DriveState::SwitchedOn);
    QTest::newRow("enabled") << 0x5637 << int(CanOpen::DriveState::OperationEnabled);
    QTest::newRow("quick-stop") << 0x4217 << int(CanOpen::DriveState::QuickStopActive);
    QTest::newRow("fault-reaction") << 0x421F << int(CanOpen::DriveState::FaultReactionActive);
    QTest::newRow("fault") << 0x4218 << int(CanOpen::DriveState::Fault);
}

void CanSessionTests::statuswordStates()
{
    QFETCH(int, word);
    QFETCH(int, state);
    QCOMPARE(int(CanOpen::driveState(quint16(word))), state);
}

void CanSessionTests::handshakeIsReadOnly()
{
    Bench bench;
    QSignalSpy info(&bench.session, &CanSession::infoReceived);
    QSignalSpy parameters(&bench.session, &CanSession::parametersReceived);
    QSignalSpy telemetry(&bench.session, &CanSession::telemetryReceived);
    QSignalSpy ready(&bench.session, &CanSession::readyChanged);
    QVERIFY(bench.idle());
    QCOMPARE(info.size(), 1);
    QCOMPARE(parameters.size(), 1);
    QCOMPARE(ready.size(), 1);
    QVERIFY(!telemetry.isEmpty());
    // Identity by expedited upload, then NMT Start addressed to this node only.
    QCOMPARE(bench.sent.at(0).id, 0x607U);
    QCOMPARE(bench.sent.at(0).data, sdo(0x40, 0x1018, 2));
    QCOMPARE(bench.sent.at(1).data, sdo(0x40, 0x1018, 3));
    QCOMPARE(bench.sent.at(2).data, sdo(0x40, 0x1017, 0));
    QCOMPARE(bench.sent.at(3).id, 0U);
    QCOMPARE(bench.sent.at(3).data, QByteArray::fromHex("0107"));
    QCOMPARE(bench.joint.console.mid(0, 3), (QList<QByteArray>{"INFO", "PARAMS", "TELEM"}));
    for (const auto &frame : bench.sent) {
        QVERIFY(!frame.extended);
        QVERIFY(frame.id <= 0x7ff && frame.data.size() <= 8);
        QVERIFY(frame.id != 0x207 && frame.id != 0x307);
        QVERIFY(frame.id != 0 || frame.data == QByteArray::fromHex("0107"));
    }
    QVERIFY(bench.joint.controlwords.isEmpty());
    QCOMPARE(bench.joint.state, State::SwitchOnDisabled);
    QCOMPARE(fields(info).value("UID"), QStringLiteral("00320024463050172038394D"));
    const auto sample = fields(telemetry);
    QVERIFY(JointProtocol::validTelemetry(sample));
    QCOMPARE(sample.value("CANOWN"), QStringLiteral("0"));
    QCOMPARE(sample.value("POS"), QStringLiteral("0"));
    QCOMPARE(sample.value("MOSmC"), QStringLiteral("31500"));
    // TELEM about twice per second, merged telemetry about ten times per second.
    const auto polls = bench.joint.console.count("TELEM");
    const auto samples = telemetry.size();
    spin(1100);
    QVERIFY(bench.joint.console.count("TELEM") >= polls + 2);
    QVERIFY(telemetry.size() >= samples + 8);
    QVERIFY(bench.session.fresh());
    QVERIFY(bench.joint.controlwords.isEmpty());
    QCOMPARE(bench.session.timeoutCount(), quint64(0));
}

void CanSessionTests::incompatibleNodeIsRejected_data()
{
    QTest::addColumn<quint32>("product");
    QTest::addColumn<quint32>("version");
    QTest::addColumn<QString>("message");
    QTest::newRow("other-product") << quint32(0x12345678) << quint32(0x00030000) << QStringLiteral("产品码");
    QTest::newRow("firmware-2.0") << quint32(CanOpen::ProductCode) << quint32(0x00020000) << QStringLiteral("固件版本过旧");
}

void CanSessionTests::incompatibleNodeIsRejected()
{
    QFETCH(quint32, product);
    QFETCH(quint32, version);
    QFETCH(QString, message);
    Bench bench([&](FakeJoint &joint) {
        joint.product = product;
        joint.version = version;
    });
    QSignalSpy errors(&bench.session, &CanSession::linkError);
    QVERIFY(waitUntil([&] { return !bench.session.isOpen(); }, 2000));
    QCOMPARE(errors.size(), 1);
    QVERIFY2(errors.first().first().toString().contains(message), qPrintable(errors.first().first().toString()));
    QCOMPARE(bench.closes, 1);
    QCOMPARE(bench.count(0), 0);
    QVERIFY(bench.joint.console.isEmpty());
    QCOMPARE(bench.joint.nmt, CanOpen::Nmt::PreOperationalState);
}

void CanSessionTests::speedEnablesThroughStateMachine()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy telemetry(&bench.session, &CanSession::telemetryReceived);
    QVERIFY(bench.command("SPEED 100", finished));
    QCOMPARE(finished.last().at(0).toString(), QStringLiteral("SPEED 100"));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK SPEED RPM=100"));
    const auto &words = bench.joint.controlwords;
    const auto shutdown = words.indexOf(0x06), switchOn = words.indexOf(0x07), enable = words.indexOf(0x0F);
    QVERIFY(shutdown >= 0 && shutdown < switchOn && switchOn < enable);
    QCOMPARE(bench.joint.state, State::OperationEnabled);
    QCOMPARE(bench.joint.modeDisplay, CanOpen::Mode::ProfileVelocity);
    QCOMPARE(bench.joint.targetVelocity, 16667);
    // RPDO2 keeps the drive enabled well past the 300 ms control timeout.
    const auto from = bench.sent.size();
    spin(700);
    QCOMPARE(bench.joint.state, State::OperationEnabled);
    QCOMPARE(bench.joint.faults, 0U);
    QVERIFY(bench.count(0x307, from) >= 10);
    // TPDO2 speed in RS485 units; CANOWN is cleared although the joint reports CAN ownership.
    QVERIFY(waitUntil([&] { return fields(telemetry).value("SPDm") == QStringLiteral("100002"); }, 1000));
    QCOMPARE(fields(telemetry).value("CANOWN"), QStringLiteral("0"));
    QCOMPARE(fields(telemetry).value("ST"), QStringLiteral("RUN"));
    QCOMPARE(fields(telemetry).value("IQ"), QStringLiteral("321"));
    for (const auto &text : bench.joint.console) QVERIFY(!text.startsWith("SPEED"));
    bench.session.emergencyStop();
    QVERIFY(waitUntil([&] { return finished.last().at(0).toString() == QStringLiteral("STOP"); }, 1500));
    QVERIFY(succeeded(finished));
    QCOMPARE(bench.joint.state, State::SwitchOnDisabled);
    QVERIFY(bench.idle());
    const auto rpdo = bench.count(0x307) + bench.count(0x207);
    spin(200);
    QCOMPARE(bench.count(0x307) + bench.count(0x207), rpdo);
}

void CanSessionTests::calibrationIsAwaited()
{
    Bench bench([](FakeJoint &joint) { joint.calibrationMs = 1500; });
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.idle());
    QElapsedTimer elapsed;
    elapsed.start();
    QVERIFY(bench.session.requestCommand("SPEED -100"));
    QVERIFY(waitUntil([&] { return !finished.isEmpty(); }, 5000));
    QVERIFY(succeeded(finished));
    QVERIFY(elapsed.elapsed() >= 1400);
    QVERIFY(bench.joint.calibrated);
    QCOMPARE(bench.joint.state, State::OperationEnabled);
    QCOMPARE(bench.joint.targetVelocity, -16667);
    QVERIFY(bench.command("STOP", finished));
    QVERIFY(succeeded(finished));
}

void CanSessionTests::positionUsesSetpointHandshake()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.command("POSITION 16384", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK POSITION COUNTS=16384"));
    QCOMPARE(bench.joint.activeTarget, 10000);
    const auto &words = bench.joint.controlwords;
    const auto raised = words.indexOf(0x3F);
    QVERIFY(raised > words.indexOf(0x0F));
    QVERIFY(words.indexOf(0x0F, raised) > raised);
    QSignalSpy telemetry(&bench.session, &CanSession::telemetryReceived);
    // MOVE is relative to the position the host last received (TPDO1).
    QVERIFY(waitUntil([&] { return !telemetry.isEmpty() && fields(telemetry).value("POS") == QStringLiteral("16384"); }, 1000));

    QVERIFY(bench.command("MOVE -8192", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK POSITION COUNTS=8192"));
    QCOMPARE(bench.joint.activeTarget, 5000);

    QVERIFY(bench.command("HOLD", finished));
    QVERIFY(succeeded(finished));
    QVERIFY(reply(finished).startsWith("OK POSITION COUNTS="));
    QVERIFY(waitUntil([&] { return bench.joint.halt; }, 500));

    QVERIFY(bench.command("SPEED 0", finished));
    QCOMPARE(reply(finished), QByteArray("OK SPEED RPM=0"));
    QCOMPARE(bench.joint.modeDisplay, CanOpen::Mode::ProfileVelocity);
    QCOMPARE(bench.joint.state, State::OperationEnabled);

    QVERIFY(bench.command("POSITION 0", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(bench.joint.modeDisplay, CanOpen::Mode::ProfilePosition);
    QCOMPARE(bench.joint.activeTarget, 0);
    QVERIFY(!bench.joint.halt);
    for (const auto &text : bench.joint.console)
        for (const auto verb : {"SPEED", "POSITION", "MOVE", "HOLD", "RESET", "MOTOR"}) QVERIFY(!text.startsWith(verb));
    QVERIFY(bench.command("STOP", finished));
    QCOMPARE(bench.joint.state, State::SwitchOnDisabled);
}

void CanSessionTests::unconfirmedModelIsNotEnabled()
{
    Bench bench([](FakeJoint &joint) { joint.confirmed = false; });
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy parameters(&bench.session, &CanSession::parametersReceived);
    QVERIFY(bench.command("SPEED 100", finished));
    QVERIFY(!succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("ERR MOTOR SELECTION REQUIRED; USE MOTOR 1..4"));
    QVERIFY(bench.joint.controlwords.isEmpty());
    QCOMPARE(bench.count(0x207) + bench.count(0x307), 0);

    QVERIFY(bench.command("MOTOR 2", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK MOTOR TYPE=2"));
    QVERIFY(bench.find(0x607, sdo(0x2F, 0x2001, 0, 2)) >= 0);
    QVERIFY(bench.joint.confirmed);
    QVERIFY(waitUntil([&] { return fields(parameters).value("MCONF") == QStringLiteral("1"); }, 1000));

    QVERIFY(bench.command("SPEED -100", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(bench.joint.targetVelocity, -16667);
    QVERIFY(bench.command("STOP", finished));
}

void CanSessionTests::refusedEnableLeavesDriveDisabled()
{
    Bench bench([](FakeJoint &joint) { joint.refuseShutdown = true; });
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.command("POSITION 100", finished));
    QVERIFY(!succeeded(finished));
    QVERIFY(reply(finished).startsWith("ERR NOT READY"));
    QCOMPARE(bench.joint.state, State::SwitchOnDisabled);
    QVERIFY(waitUntil([&] { return bench.joint.controlwords.last() == 0; }, 500));
    QVERIFY(bench.idle());
    const auto rpdo = bench.count(0x207) + bench.count(0x307);
    spin(200);
    QCOMPARE(bench.count(0x207) + bench.count(0x307), rpdo);
}

void CanSessionTests::textCommandsUseDomainObject()
{
    // The console answers after 40 ms: upload requests are refused with 0x08000022 and polled.
    Bench bench([](FakeJoint &joint) { joint.consoleDelayMs = 40; });
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy parameters(&bench.session, &CanSession::parametersReceived);
    QVERIFY(bench.idle());
    const auto from = bench.sent.size();
    QVERIFY(bench.command("PVEL 150", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK PVEL"));
    QVERIFY(bench.joint.console.contains("PVEL 150"));
    // One framed request (18 bytes) by segmented download to 0x2020.
    QVERIFY(bench.find(0x607, sdo(0x21, 0x2020, 0, 18), from) >= 0);
    QVERIFY(waitUntil([&] { return fields(parameters).value("PVEL") == QStringLiteral("150"); }, 1000));

    QVERIFY(bench.command("ZEROPOS", finished));
    QCOMPARE(reply(finished), QByteArray("OK ZEROPOS"));
    QVERIFY(bench.command("BOGUS", finished));
    QVERIFY(!succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("ERR COMMAND; SEND HELP"));
    QVERIFY(bench.command("START 100", finished));
    QCOMPARE(reply(finished), QByteArray("ERR USE CIA402"));
    QVERIFY(!bench.joint.console.contains("START 100"));
    QCOMPARE(bench.session.timeoutCount(), quint64(0));
}

void CanSessionTests::lostSdoRepliesAreRetried()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy errors(&bench.session, &CanSession::linkError);
    int drops = 2;
    bench.joint.drop = [&drops](const CanFrame &frame) {
        return frame.id == 0x587 && frame.data.startsWith(QByteArray::fromHex("60012000")) && drops-- > 0;
    };
    QVERIFY(bench.command("MOTOR 2", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(bench.session.timeoutCount(), quint64(2));
    QVERIFY(errors.isEmpty());

    drops = 3;
    QVERIFY(bench.idle());
    QVERIFY(bench.session.requestCommand("MOTOR 2"));
    QVERIFY(waitUntil([&] { return !bench.session.isOpen(); }, 2000));
    QCOMPARE(errors.size(), 1);
    QVERIFY(errors.first().first().toString().contains(QStringLiteral("0x2001")));
    QVERIFY(!succeeded(finished));
    QCOMPARE(bench.session.timeoutCount(), quint64(5));
}

void CanSessionTests::lostSegmentReplyIsRepeated()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    bool armed = true;
    bench.joint.drop = [&](const CanFrame &frame) {
        if (!armed || frame.id != 0x587 || quint8(frame.data.at(0)) != 0x30) return false;
        for (auto i = bench.sent.size() - 1; i >= 0; --i) {
            const auto &request = bench.sent.at(i);
            if (request.id != 0x607 || quint8(request.data.at(0)) != 0x21) continue;
            if (quint8(request.data.at(4)) != 18) return false;
            armed = false;
            return true;
        }
        return false;
    };
    QVERIFY(bench.command("PVEL 150", finished));
    QVERIFY(succeeded(finished));
    QVERIFY(!armed);
    QCOMPARE(bench.joint.console.count("PVEL 150"), 1);
    QCOMPARE(bench.session.timeoutCount(), quint64(1));
    for (const auto &frame : bench.sent) QVERIFY(frame.id != 0x607 || quint8(frame.data.at(0)) != 0x80);
}

void CanSessionTests::stoppedNodeIsIdentified()
{
    // A node left in NMT Stopped answers no SDO; its heartbeat (state 4) gets one
    // NMT pre-operational, which starts no PDO, and the identification completes.
    Bench bench([](FakeJoint &joint) { joint.nmt = CanOpen::Nmt::Stopped; });
    QSignalSpy ready(&bench.session, &CanSession::readyChanged);
    QVERIFY(bench.idle(8000));
    QCOMPARE(ready.size(), 1);
    qsizetype preop = -1, start = -1;
    for (qsizetype i = 0; i < bench.sent.size(); ++i) {
        const auto &frame = bench.sent.at(i);
        if (frame.id != 0) continue;
        if (frame.data == QByteArray::fromHex("8007") && preop < 0) preop = i;
        if (frame.data == QByteArray::fromHex("0107") && start < 0) start = i;
    }
    QVERIFY(preop >= 0);
    QVERIFY(start > preop);
    QVERIFY(bench.joint.controlwords.isEmpty());
}

void CanSessionTests::silentNodeIsDetected()
{
    Bench bench([](FakeJoint &joint) { joint.heartbeatMs = 100; });
    QSignalSpy errors(&bench.session, &CanSession::linkError);
    QVERIFY(bench.idle());
    bench.joint.silent = true;
    QElapsedTimer elapsed;
    elapsed.start();
    QVERIFY(waitUntil([&] { return !bench.session.isOpen(); }, 1500));
    QVERIFY(elapsed.elapsed() < 600);
    QCOMPARE(errors.size(), 1);
    QVERIFY(errors.first().first().toString().contains(QStringLiteral("掉线")));
    QCOMPARE(bench.closes, 1);
}

void CanSessionTests::stopIsImmediateAndConfirmed()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.command("SPEED 200", finished));
    QVERIFY(bench.idle());
    const auto at = bench.sent.size();
    bench.session.emergencyStop();
    // Disable Voltage leaves synchronously: RPDO2 first, then the SDO controlword write.
    QVERIFY(bench.sent.size() >= at + 2);
    QCOMPARE(bench.sent.at(at).id, 0x307U);
    QCOMPARE(bench.sent.at(at).data, QByteArray(6, '\0'));
    QVERIFY(bench.find(0x607, sdo(0x2B, 0x6040, 0, 0), at) > at);
    QVERIFY(waitUntil([&] { return finished.last().at(0).toString() == QStringLiteral("STOP"); }, 1000));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK STOP PWM OFF"));
    QCOMPARE(bench.joint.state, State::SwitchOnDisabled);
    QCOMPARE(bench.find(0, QByteArray::fromHex("0207")), qsizetype(-1));
    QVERIFY(bench.idle());
}

void CanSessionTests::stopFallsBackToNmtStop()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.command("SPEED 200", finished));
    QVERIFY(bench.idle());
    bench.joint.ignoreDisable = true;
    const auto at = bench.sent.size();
    bench.session.emergencyStop();
    QVERIFY(waitUntil([&] { return finished.last().at(0).toString() == QStringLiteral("STOP"); }, 2000));
    QVERIFY(succeeded(finished));
    const auto stop = bench.find(0, QByteArray::fromHex("0207"), at);
    QVERIFY(stop > at);
    QVERIFY(bench.find(0, QByteArray::fromHex("0107"), stop) > stop);
    QCOMPARE(bench.joint.state, State::SwitchOnDisabled);
    QVERIFY(waitUntil([&] { return bench.joint.nmt == CanOpen::Nmt::Operational; }, 500));
    QVERIFY(bench.idle());
    QVERIFY(bench.session.isOpen());
}

void CanSessionTests::stopPreemptsDomainTransfer()
{
    Bench bench;
    QSignalSpy parameters(&bench.session, &CanSession::parametersReceived);
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.idle());
    // Hold a 0x2020 upload mid-way by losing one segment reply.
    int segments = 0;
    bool armed = true;
    bench.joint.drop = [&](const CanFrame &frame) {
        if (!armed || frame.id != 0x587 || (quint8(frame.data.at(0)) & 0xE0) != 0 || ++segments < 10) return false;
        armed = false;
        return true;
    };
    const auto before = parameters.size();
    bench.session.requestParameters();
    QVERIFY(waitUntil([&] { return !armed; }, 1000));
    spin(20);
    const auto at = bench.sent.size();
    bench.session.emergencyStop();
    QCOMPARE(bench.sent.at(at).id, 0x307U);
    QCOMPARE(bench.sent.at(at + 1).data, sdo(0x80, 0x2020, 0, CanOpen::Abort::General));
    QCOMPARE(bench.sent.at(at + 2).data, sdo(0x2B, 0x6040, 0, 0));
    QVERIFY(waitUntil([&] { return !finished.isEmpty(); }, 1000));
    QVERIFY(succeeded(finished));
    QVERIFY(waitUntil([&] { return parameters.size() > before && !bench.session.busy(); }, 3000));
    QCOMPARE(bench.session.timeoutCount(), quint64(0));
}

void CanSessionTests::faultResetUsesRisingEdge()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy telemetry(&bench.session, &CanSession::telemetryReceived);
    QVERIFY(bench.command("SPEED 100", finished));
    QVERIFY(bench.idle());
    bench.joint.fault(0x2310, 1U << 2);
    QVERIFY(waitUntil([&] { return fields(telemetry).value("FLT") == QStringLiteral("4"); }, 1000));
    spin(60);
    const auto rpdo = bench.count(0x307);
    spin(200);
    QCOMPARE(bench.count(0x307), rpdo); // keepalive released after the fault

    bench.joint.faultPersists = true;
    QVERIFY(bench.command("RESET", finished));
    QVERIFY(!succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("ERR FAULT RESET REQUIRED"));
    QCOMPARE(bench.joint.state, State::Fault);

    // With FLT != 0 the firmware answers the SDO, then restarts the MCU.
    bench.joint.faultPersists = false;
    bench.joint.resetRestarts = true;
    const auto from = bench.joint.controlwords.size();
    const auto sentFrom = bench.sent.size();
    QVERIFY(bench.command("RESET", finished, 4000));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK RESETTING"));
    const auto tail = bench.joint.controlwords.mid(from);
    QVERIFY(tail.indexOf(0x00) >= 0 && tail.indexOf(0x80) > tail.indexOf(0x00));
    QCOMPARE(bench.joint.state, State::SwitchOnDisabled);
    QCOMPARE(bench.joint.faults, 0U);
    QCOMPARE(bench.joint.nmt, CanOpen::Nmt::Operational);
    QVERIFY(bench.find(0, QByteArray::fromHex("0107"), sentFrom) >= sentFrom);
    QCOMPARE(bench.count(0x307, sentFrom) + bench.count(0x207, sentFrom), 0);
    QCOMPARE(bench.session.timeoutCount(), quint64(0));
    QVERIFY(bench.session.isOpen());
}

void CanSessionTests::closeDisablesOnlyOwnMotion()
{
    {
        Bench bench;
        QVERIFY(bench.idle());
        const auto count = bench.sent.size();
        bench.session.disconnectPort();
        QCOMPARE(bench.sent.size(), count);
        QCOMPARE(bench.closes, 1);
    }
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.command("SPEED 100", finished));
    const auto count = bench.sent.size();
    bench.session.disconnectPort();
    QCOMPARE(bench.sent.size(), count + 2);
    QCOMPARE(bench.sent.at(count).data, QByteArray(6, '\0'));
    QCOMPARE(bench.sent.at(count + 1).data, sdo(0x2B, 0x6040, 0, 0));
    QVERIFY(waitUntil([&] { return bench.joint.state == State::SwitchOnDisabled; }, 500));
}

void CanSessionTests::armMotionIsKeptAliveAndStopped()
{
    Bench bench([](FakeJoint &joint) { joint.arm = true; });
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy telemetry(&bench.session, &CanSession::telemetryReceived);
    QVERIFY(bench.idle());
    spin(300);
    QVERIFY(bench.joint.keepalives.isEmpty()); // nothing extra while the arm is off

    QVERIFY(bench.command("ARMLOAD 1250 300", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK ARMLOAD G=1250 MM=300"));
    QVERIFY(bench.joint.keepalives.isEmpty());

    QVERIFY(bench.command("ARM 90000", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK ARM TARGET=90000"));
    QVERIFY(bench.joint.console.contains("ARM 90000"));
    // Local motion over 0x2020: the CiA 402 drive stays in Switch On Disabled, no RPDO.
    QVERIFY(bench.joint.controlwords.isEmpty());
    QCOMPARE(bench.count(0x207) + bench.count(0x307), 0);
    QVERIFY(waitUntil([&] { return fields(telemetry).value("MODE") == QStringLiteral("ARM"); }, 1000));
    QVERIFY(JointProtocol::armActive(fields(telemetry)));

    // An expedited read of 0x2021 every 200 ms while the arm moves.
    const auto from = bench.joint.keepalives.size();
    spin(1100);
    const auto reads = bench.joint.keepalives.mid(from);
    QVERIFY2(reads.size() >= 4, qPrintable(QString::number(reads.size())));
    for (qsizetype i = 1; i < reads.size(); ++i) QVERIFY(reads.at(i) - reads.at(i - 1) <= 300);
    QVERIFY(bench.find(0x607, sdo(0x40, 0x2021, 0)) >= 0);
    QCOMPARE(bench.joint.armState, 2);
    QCOMPARE(bench.joint.armWatchdogStops, 0);

    // STOP ends arm motion through the text channel; no NMT Stop is needed.
    const auto at = bench.sent.size();
    bench.session.emergencyStop();
    QVERIFY(waitUntil([&] { return finished.last().at(0).toString() == QStringLiteral("STOP"); }, 1000));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK STOP PWM OFF"));
    QCOMPARE(bench.joint.armState, 0);
    QVERIFY(bench.joint.console.indexOf("STOP") > bench.joint.console.indexOf("ARM 90000"));
    QCOMPARE(bench.find(0, QByteArray::fromHex("0207"), at), qsizetype(-1));
    QVERIFY(bench.idle());
    // The damping brake that lowers the arm (OK STOP ARM BRAKE, ARMBR=1) needs no keepalive.
    QVERIFY(waitUntil([&] { return fields(telemetry).value("ARMBR") == QStringLiteral("1"); }, 500));
    QVERIFY(!JointProtocol::armActive(fields(telemetry)));
    const auto stopped = bench.joint.keepalives.size();
    QVERIFY(waitUntil([&] { return fields(telemetry).value("ARMBR") == QStringLiteral("0"); }, 1500));
    spin(300);
    QCOMPARE(bench.joint.keepalives.size(), stopped);
    QVERIFY(bench.session.isOpen());
}

void CanSessionTests::armSwingIsKeptAliveUntilStopped()
{
    // ARMSWING goes back and forth until stopped (minutes): the 0x2021 keepalive runs all along.
    Bench bench([](FakeJoint &joint) { joint.arm = true; });
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy telemetry(&bench.session, &CanSession::telemetryReceived);
    QVERIFY(bench.command("ARMSWING -30000 30000", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK ARMSWING A=-30000 B=30000"));
    QVERIFY(bench.joint.console.contains("ARMSWING -30000 30000"));
    QVERIFY(bench.joint.controlwords.isEmpty());
    QVERIFY(waitUntil([&] { return fields(telemetry).value("ARMSW") == QStringLiteral("1"); }, 1000));
    QVERIFY(JointProtocol::armActive(fields(telemetry)));

    const auto from = bench.joint.keepalives.size();
    spin(3200);
    const auto reads = bench.joint.keepalives.mid(from);
    QVERIFY2(reads.size() >= 12, qPrintable(QString::number(reads.size())));
    for (qsizetype i = 1; i < reads.size(); ++i) QVERIFY(reads.at(i) - reads.at(i - 1) <= 300);
    QVERIFY(bench.joint.armSwinging);
    QCOMPARE(bench.joint.armState, 2);
    QCOMPARE(bench.joint.armWatchdogStops, 0);

    // STOP ends the swing through the text channel, like a move.
    bench.session.emergencyStop();
    QVERIFY(waitUntil([&] { return finished.last().at(0).toString() == QStringLiteral("STOP"); }, 1000));
    QVERIFY(succeeded(finished));
    QCOMPARE(bench.joint.armState, 0);
    QVERIFY(!bench.joint.armSwinging);
    QVERIFY(bench.joint.console.indexOf("STOP") > bench.joint.console.indexOf("ARMSWING -30000 30000"));
    QVERIFY(waitUntil([&] { return fields(telemetry).value("ARMSW") == QStringLiteral("0"); }, 1500));
    QVERIFY(bench.session.isOpen());
}

void CanSessionTests::encoderFreeSpeedIsKeptAliveUntilStopped()
{
    // IFSPEED runs without the encoder over 0x2020 like the arm: no CiA 402 control, kept alive by
    // the 0x2021 reads as long as it runs, ended by the text STOP.
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy telemetry(&bench.session, &CanSession::telemetryReceived);
    QVERIFY(bench.command("IFSPEED 100", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK IFSPEED RPM=100"));
    QVERIFY(bench.joint.console.contains("IFSPEED 100"));
    QVERIFY(bench.joint.controlwords.isEmpty());
    QVERIFY(waitUntil([&] { return fields(telemetry).value("MODE") == QStringLiteral("IFSPEED"); }, 1000));
    QVERIFY(JointProtocol::localMotionActive(fields(telemetry)));
    QVERIFY(!JointProtocol::armActive(fields(telemetry)));

    const auto from = bench.joint.keepalives.size();
    spin(3200);
    const auto reads = bench.joint.keepalives.mid(from);
    QVERIFY2(reads.size() >= 12, qPrintable(QString::number(reads.size())));
    for (qsizetype i = 1; i < reads.size(); ++i) QVERIFY(reads.at(i) - reads.at(i - 1) <= 300);
    QVERIFY(bench.joint.ifSpeed);
    QCOMPARE(bench.joint.ifSpeedWatchdogStops, 0);

    // A new speed while it runs goes the same way.
    QVERIFY(bench.command("IFSPEED -50", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK IFSPEED RPM=-50"));

    bench.session.emergencyStop();
    QVERIFY(waitUntil([&] { return finished.last().at(0).toString() == QStringLiteral("STOP"); }, 1000));
    QVERIFY(succeeded(finished));
    QVERIFY(!bench.joint.ifSpeed);
    QVERIFY(bench.joint.console.lastIndexOf("STOP") > bench.joint.console.indexOf("IFSPEED -50"));
    QVERIFY(waitUntil([&] { return fields(telemetry).value("MODE") == QStringLiteral("OFF"); }, 1500));
    QVERIFY(!JointProtocol::localMotionActive(fields(telemetry)));
    const auto stopped = bench.joint.keepalives.size();
    spin(600);
    QCOMPARE(bench.joint.keepalives.size(), stopped);
    QVERIFY(bench.session.isOpen());
}

void CanSessionTests::armStopFallsBackToNmtStop()
{
    Bench bench([](FakeJoint &joint) { joint.arm = true; joint.refuseArmStop = true; });
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.command("ARMHOLD", finished));
    QCOMPARE(reply(finished), QByteArray("OK ARMHOLD ANG=0"));
    QCOMPARE(bench.joint.armState, 3);
    const auto at = bench.sent.size();
    bench.session.emergencyStop();
    QVERIFY(waitUntil([&] { return finished.last().at(0).toString() == QStringLiteral("STOP"); }, 2000));
    QVERIFY(succeeded(finished));
    const auto stop = bench.find(0, QByteArray::fromHex("0207"), at);
    QVERIFY(stop > at);
    QVERIFY(bench.find(0, QByteArray::fromHex("0107"), stop) > stop);
    QCOMPARE(bench.joint.armState, 0);
    QVERIFY(waitUntil([&] { return bench.joint.nmt == CanOpen::Nmt::Operational; }, 500));
    QVERIFY(bench.idle());
    QVERIFY(bench.session.isOpen());
}

void CanSessionTests::armStopCoversCommandInFlight()
{
    // The node is still executing ARM when STOP is pressed: the reply is never seen,
    // the motion starts anyway and must still be ended through 0x2020.
    Bench bench([](FakeJoint &joint) { joint.arm = true; joint.consoleDelayMs = 60; });
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.idle());
    QVERIFY(bench.session.requestCommand("ARM -45000"));
    QVERIFY(waitUntil([&] { return bench.joint.console.contains("ARM -45000"); }, 1000));
    bench.session.emergencyStop();
    QCOMPARE(finished.first().at(0).toString(), QStringLiteral("ARM -45000"));
    QVERIFY(!finished.first().at(1).toBool());
    QVERIFY(waitUntil([&] { return finished.last().at(0).toString() == QStringLiteral("STOP"); }, 2000));
    QVERIFY(succeeded(finished));
    QVERIFY(bench.joint.console.indexOf("STOP") > bench.joint.console.indexOf("ARM -45000"));
    QCOMPARE(bench.joint.armState, 0);
    QVERIFY(bench.idle());
}

void CanSessionTests::rebootRestartsNode()
{
    Bench bench;
    QVERIFY(bench.idle());
    const auto from = bench.sent.size();
    bench.joint.reboot();
    QVERIFY(waitUntil([&] { return bench.joint.nmt == CanOpen::Nmt::Operational; }, 1000));
    QVERIFY(bench.find(0, QByteArray::fromHex("0107"), from) >= from);
    QVERIFY(bench.session.isOpen());
    QVERIFY(bench.idle());
}

void CanSessionTests::malformedFramesAreCounted()
{
    Bench bench;
    QVERIFY(bench.idle());
    QSignalSpy counters(&bench.session, &CanSession::countersChanged);
    CanFrame bad;
    bad.id = 0x187;
    bad.data = QByteArray(6, '\0');
    bench.session.receiveFrame(bad);
    QCOMPARE(counters.last().at(1).toULongLong(), 1ULL);
    bad.id = 0x587;
    bad.data = QByteArray(5, '\0');
    bench.session.receiveFrame(bad);
    QCOMPARE(counters.last().at(1).toULongLong(), 2ULL);
    bad.extended = true;
    bad.id = 0x187;
    bench.session.receiveFrame(bad);
    QCOMPARE(counters.size(), 2);
    QVERIFY(bench.session.isOpen());
}

void CanSessionTests::invalidNodeNeverSends_data()
{
    QTest::addColumn<int>("node");
    QTest::newRow("broadcast") << 0;
    QTest::newRow("negative") << -1;
    QTest::newRow("out-of-range") << 128;
    QTest::newRow("byte-overflow") << 257;
}

void CanSessionTests::invalidNodeNeverSends()
{
    QFETCH(int, node);
    CanSession session;
    QSignalSpy errors(&session, &CanSession::linkError);
    QList<CanFrame> sent;
    session.attachTransport([&](const CanFrame &frame) { sent.append(frame); return true; }, {}, node);
    QVERIFY(!session.isOpen());
    QVERIFY(!session.busy());
    QVERIFY(sent.isEmpty());
    QCOMPARE(errors.size(), 1);
}

void CanSessionTests::firmwareCanCountersAreLogged()
{
    Bench bench([](FakeJoint &joint) { joint.telemetryExtra = " CANTEC=0 CANREC=0 CANBO=0 CANLOST=0"; });
    QStringList logs;
    QObject::connect(&bench.session, &CanSession::logMessage, &bench.pump, [&](const QString &m) {
        if (m.contains(QStringLiteral("固件 CAN 计数"))) logs << m;
    });
    QVERIFY(bench.idle());
    spin(700); // a clean baseline is silent
    QVERIFY(logs.isEmpty());
    bench.joint.telemetryExtra = " CANTEC=96 CANREC=3 CANBO=2 CANLOST=5";
    QVERIFY(waitUntil([&] { return !logs.isEmpty(); }, 2000));
    QVERIFY(logs.first().contains(QStringLiteral("TEC=96 REC=3 总线关闭=2 丢帧=5")));
    spin(1200); // unchanged counters add no line
    QCOMPARE(logs.size(), 1);
    bench.joint.telemetryExtra = " CANTEC=96 CANREC=3 CANBO=3 CANLOST=5";
    QVERIFY(waitUntil([&] { return logs.size() == 2; }, 2000));
    QVERIFY(logs.last().contains(QStringLiteral("总线关闭=3")));
}

QTEST_GUILESS_MAIN(CanSessionTests)
#include "tst_cansession.moc"
