#include "protocol.h"
#include "serialsession.h"

#include <QElapsedTimer>
#include <QSignalSpy>
#include <QtTest>

#include <cstring>
#include <limits>

extern "C" {
#include "joint_rs485.h"
}

namespace {
const QByteArray kInfo(
    "INFO API=1 FWVER=65541 RS485API=1 CANAPI=1 NODE=1 CANID=1 "
    "UID=0123456789ABCDEF01234567 ENCRES=16384 HW=STM32G473 "
    "CAPS=TELEM,PARAMS,SPEED,POSITION,CURRENTCFG,TUNE,CALSTORE");
const QByteArray kParameters(
    "PARAMS API=1 TAPI=1 CAPI=1 NVAPI=1 SKP=1500 SKI=1000 PPK=20 SWIN=20 "
    "ICC=800 ICP=1200 IPT=300 IRT=2000 IRATE=1000 IFRATE=2000 IUSED=0 "
    "NVCAL=1 NVE0=123 MTYPE=1 MCONF=1 GEAR=6 POLES=21 EDIR=1 E0=123 "
    "Uoff=2048 Voff=2048 PERF=0 RMAX=3570 PVEL=300 VLIM=500 SMOD=100 "
    "PLIM=0 PMIN=-1000000000 PMAX=1000000000 CANID=1 NODE=1 BAUD=115200 "
    "CAL=1 ENCRES=16384");
const QByteArray kTelemetry(
    "TELEM API=1 MS=1234 ST=WAIT MODE=OFF EN=0 MOE=0 START=0 AST=PASS FLT=0 "
    "ANG=123 ENC=1 SPDm=-321 SPDV=1 POS=-123456789012 PTGT=987654321 "
    "IQ=-25 IQref=0 ID=12 BUSmV=24000 MOSmC=35000 MOSOK=1 "
    "MOTmC=32000 MOTOK=1 MOTLIVE=1 MTYPE=1 MCONF=1 GEAR=6 "
    "RMAX=3570 CANOWN=0 PLIM=0 CAL=1 PVEL=300 INPOS=0 PWR=0 READY=1 HAGE=0");

class FakeDuplex final : public QIODevice
{
public:
    FakeDuplex() { open(QIODevice::ReadWrite | QIODevice::Unbuffered); }
    bool isSequential() const override { return true; }
    qint64 bytesAvailable() const override { return incoming.size() + QIODevice::bytesAvailable(); }
    void enqueue(const QByteArray &bytes)
    {
        incoming += bytes;
        emit readyRead();
    }

    QVector<QByteArray> writes;

protected:
    qint64 readData(char *data, qint64 maximum) override
    {
        const qint64 size = qMin(maximum, qint64(incoming.size()));
        std::memcpy(data, incoming.constData(), size_t(size));
        incoming.remove(0, size);
        return size;
    }
    qint64 writeData(const char *data, qint64 size) override
    {
        writes.append(QByteArray(data, size));
        return size;
    }

private:
    QByteArray incoming;
};

JointProtocol::Frame requestAt(const FakeDuplex &device, qsizetype index)
{
    JointProtocol::Decoder decoder;
    const auto frames = decoder.feed(device.writes.at(index));
    // All writes in framed tests must be one complete protocol request.
    if (frames.size() != 1 || frames.first().type != 1)
        qFatal("The host wrote an invalid request frame");
    return frames.first();
}

bool waitForWrites(const FakeDuplex &device, qsizetype count, int timeout = 350)
{
    QElapsedTimer timer;
    timer.start();
    while (device.writes.size() < count && timer.elapsed() < timeout)
        QTest::qWait(5);
    return device.writes.size() >= count;
}

void replyTo(FakeDuplex &device, qsizetype index, const QByteArray &reply)
{
    const auto request = requestAt(device, index);
    device.enqueue(JointProtocol::encode(request.node, 2, request.sequence, reply));
}

bool handshake(SerialSession &session, FakeDuplex &device,
               SerialSession::Transport transport = SerialSession::Transport::Rs485)
{
    const bool framed = transport == SerialSession::Transport::Rs485;
    session.attachDevice(&device, transport, 1);
    const QByteArray replies[] = {kInfo, kParameters, kTelemetry};
    const QByteArray requests[] = {"INFO", "PARAMS", "TELEM"};
    for (qsizetype i = 0; i < 3; ++i) {
        if (!waitForWrites(device, i + 1))
            return false;
        if ((framed ? requestAt(device, i).payload : device.writes.at(i).trimmed()) != requests[i])
            return false;
        if (framed)
            replyTo(device, i, replies[i]);
        else
            device.enqueue(replies[i] + "\r\n");
    }
    return session.ready() && session.fresh();
}

void feedFirmware(joint_rs485_t &firmware, const QByteArray &bytes)
{
    for (unsigned char byte : bytes)
        joint_rs485_receive(&firmware, byte, 1);
}
} // namespace

class ProtocolTests final : public QObject
{
    Q_OBJECT

private slots:
    void crcKnownVector();
    void firmwareInterop_data();
    void firmwareInterop();
    void firmwareRejectsWrongAddressAndCorruptCrc();
    void firmwareResponseOverflowIsAnError();
    void decoderFragmentedFrames();
    void decoderRecoversAfterCorruption();
    void encoderBounds();
    void signed64Fields();
    void telemetryRequiresAllFields();
    void parametersRequireCompleteValidValues();
    void handshakeNeedsAllThreeReplies();
    void handshakeRejectsInvalidReplies_data();
    void handshakeRejectsInvalidReplies();
    void wrongAddressSequenceAndTypeDoNotAcknowledge();
    void uartAsyncLinesDoNotAcknowledge();
    void uartCalibrationEventDoesNotConsumeReply_data();
    void uartCalibrationEventDoesNotConsumeReply();
    void uartCalibrationEventRequiresExactMatch();
    void commandErrorDoesNotReportSuccess();
    void writeRemainsBusyUntilReadback();
    void stopPreemptsPendingReadback();
    void readonlyDisconnectDoesNotStop_data();
    void readonlyDisconnectDoesNotStop();
    void readonlyTimeoutDoesNotStop();
    void explicitStopIsAllowedBeforeHandshake();
    void pendingExplicitStopIsSentOnHandshakeTimeout();
    void timeoutClosesAndNeverRetriesMovement();
    void acceptedMotionCannotMaskLinkLoss_data();
    void acceptedMotionCannotMaskLinkLoss();
    void stopClearsPendingMovement();
    void armCommandsStayInRange();
    void armTelemetryIsOptional();
    void armParametersAreOptional();
    void armMotionIsLocalAndStoppedOnClose();
    void armSwingIsLocalAndStoppedOnClose();
};

void ProtocolTests::crcKnownVector()
{
    const QByteArray bytes("123456789");
    QCOMPARE(JointProtocol::crc16(bytes), quint16(0x4b37));
    QCOMPARE(joint_rs485_crc(reinterpret_cast<const uint8_t *>(bytes.constData()), uint16_t(bytes.size())),
             uint16_t(0x4b37));
    QCOMPARE(JointProtocol::crc16({}), quint16(0xffff));
}

void ProtocolTests::firmwareInterop_data()
{
    QTest::addColumn<QByteArray>("command");
    QTest::addColumn<QByteArray>("response");
    QTest::addColumn<quint16>("sequence");
    QTest::newRow("info") << QByteArray("INFO") << kInfo << quint16(1);
    QTest::newRow("telemetry-signed-64-bit") << QByteArray("TELEM") << kTelemetry << quint16(0x1234);
    QTest::newRow("largest-command-and-response") << QByteArray(63, 'A') << QByteArray(4096, 'R') << quint16(0xffff);
}

void ProtocolTests::firmwareInterop()
{
    QFETCH(QByteArray, command);
    QFETCH(QByteArray, response);
    QFETCH(quint16, sequence);
    joint_rs485_t firmware;
    joint_rs485_init(&firmware, 17);
    feedFirmware(firmware, JointProtocol::encode(17, 1, sequence, command));
    char received[RS485_COMMAND_MAX + 1] = {};
    QVERIFY(joint_rs485_command(&firmware, received));
    QCOMPARE(QByteArray(received), command);
    QCOMPARE(firmware.sequence, sequence);
    for (unsigned char byte : response)
        joint_rs485_putc(&firmware, byte);
    joint_rs485_finish(&firmware);
    const QByteArray bytes(reinterpret_cast<const char *>(firmware.tx), firmware.tx_size);
    QCOMPARE(bytes, JointProtocol::encode(17, 2, sequence, response));
    JointProtocol::Decoder decoder;
    const auto replies = decoder.feed(bytes);
    QCOMPARE(replies.size(), qsizetype(1));
    QCOMPARE(replies.first().node, quint8(17));
    QCOMPARE(replies.first().type, quint8(2));
    QCOMPARE(replies.first().sequence, sequence);
    QCOMPARE(replies.first().payload, response);
}

void ProtocolTests::firmwareRejectsWrongAddressAndCorruptCrc()
{
    joint_rs485_t firmware;
    joint_rs485_init(&firmware, 1);
    char command[RS485_COMMAND_MAX + 1] = {};
    feedFirmware(firmware, JointProtocol::encode(2, 1, 10, "INFO"));
    QVERIFY(!joint_rs485_command(&firmware, command));
    auto damaged = JointProtocol::encode(1, 1, 11, "INFO");
    damaged[damaged.size() - 1] ^= char(0x80);
    feedFirmware(firmware, damaged);
    QVERIFY(!joint_rs485_command(&firmware, command));
    feedFirmware(firmware, JointProtocol::encode(1, 1, 12, "PARAMS"));
    QVERIFY(joint_rs485_command(&firmware, command));
    QCOMPARE(QByteArray(command), QByteArray("PARAMS"));
    QCOMPARE(firmware.sequence, uint16_t(12));
}

void ProtocolTests::firmwareResponseOverflowIsAnError()
{
    joint_rs485_t firmware;
    joint_rs485_init(&firmware, 1);
    feedFirmware(firmware, JointProtocol::encode(1, 1, 7, "PARAMS"));
    char command[RS485_COMMAND_MAX + 1] = {};
    QVERIFY(joint_rs485_command(&firmware, command));
    for (int i = 0; i <= RS485_PAYLOAD_MAX; ++i)
        joint_rs485_putc(&firmware, 'X');
    joint_rs485_finish(&firmware);
    JointProtocol::Decoder decoder;
    const auto replies = decoder.feed(QByteArray(reinterpret_cast<const char *>(firmware.tx), firmware.tx_size));
    QCOMPARE(replies.size(), qsizetype(1));
    QCOMPARE(replies.first().payload, QByteArray("ERR RESPONSE OVERFLOW\r\n"));
}

void ProtocolTests::decoderFragmentedFrames()
{
    const auto first = JointProtocol::encode(1, 2, 99, kTelemetry);
    const auto second = JointProtocol::encode(1, 2, 100, "OK STOP");
    JointProtocol::Decoder decoder;
    QVERIFY(decoder.feed(QByteArray::fromHex("00ffa5")).isEmpty());
    QVector<JointProtocol::Frame> frames;
    // Include a repeated sync byte and split every header, payload and CRC byte.
    for (char byte : first + second)
        frames += decoder.feed(QByteArray(1, byte));
    QCOMPARE(frames.size(), qsizetype(2));
    QCOMPARE(frames.at(0).sequence, quint16(99));
    QCOMPARE(frames.at(0).payload, kTelemetry);
    QCOMPARE(frames.at(1).payload, QByteArray("OK STOP"));
    QCOMPARE(decoder.errors(), quint64(0));
}

void ProtocolTests::decoderRecoversAfterCorruption()
{
    auto corruptCrc = JointProtocol::encode(1, 2, 1, "OK SPEED");
    corruptCrc[8] ^= char(0x01);
    auto invalidLength = JointProtocol::encode(1, 2, 2, "OK STOP");
    invalidLength[6] = char(0xff);
    invalidLength[7] = char(0xff);
    const auto valid = JointProtocol::encode(1, 2, 3, kTelemetry);
    JointProtocol::Decoder decoder;
    const auto frames = decoder.feed(corruptCrc + invalidLength + QByteArray("noise") + valid);
    QCOMPARE(frames.size(), qsizetype(1));
    QCOMPARE(frames.first().sequence, quint16(3));
    QCOMPARE(frames.first().payload, kTelemetry);
    QVERIFY(decoder.errors() >= 2);
    decoder.clear();
    QCOMPARE(decoder.errors(), quint64(0));
    QVERIFY(decoder.feed(valid.left(6)).isEmpty());
    decoder.clear();
    QVERIFY(decoder.feed(valid.mid(6)).isEmpty());
    QCOMPARE(decoder.feed(valid).size(), qsizetype(1));
}

void ProtocolTests::encoderBounds()
{
    QVERIFY(JointProtocol::encode(0, 1, 1, "INFO").isEmpty());
    QVERIFY(JointProtocol::encode(248, 1, 1, "INFO").isEmpty());
    QVERIFY(JointProtocol::encode(1, 3, 1, "INFO").isEmpty());
    QVERIFY(JointProtocol::encode(1, 1, 1, {}).isEmpty());
    QVERIFY(JointProtocol::encode(1, 1, 1, QByteArray(64, 'X')).isEmpty());
    QVERIFY(JointProtocol::encode(1, 2, 1, QByteArray(4097, 'X')).isEmpty());
    QVERIFY(!JointProtocol::encode(247, 1, 0, QByteArray(63, 'X')).isEmpty());
}

void ProtocolTests::signed64Fields()
{
    const auto fields = JointProtocol::parseFields(
        "TELEM POS=-9223372036854775808 PTGT=9223372036854775807 BAD=9223372036854775808 TEXT=oops\r\n");
    qint64 value = 0;
    QVERIFY(JointProtocol::integer(fields, QStringLiteral("POS"), &value));
    QCOMPARE(value, std::numeric_limits<qint64>::min());
    QVERIFY(JointProtocol::integer(fields, QStringLiteral("PTGT"), &value));
    QCOMPARE(value, std::numeric_limits<qint64>::max());
    QVERIFY(!JointProtocol::integer(fields, QStringLiteral("BAD"), &value));
    QVERIFY(!JointProtocol::integer(fields, QStringLiteral("TEXT"), &value));
    QVERIFY(!JointProtocol::integer(fields, QStringLiteral("MISSING"), &value));
    QCOMPARE(value, std::numeric_limits<qint64>::max());
}

void ProtocolTests::telemetryRequiresAllFields()
{
    const auto valid = JointProtocol::parseFields(kTelemetry);
    QVERIFY(JointProtocol::validTelemetry(valid));
    const auto requiredKeys = QByteArray(
        "API MS ST MODE EN MOE START FLT ANG ENC SPDm SPDV POS PTGT IQ BUSmV "
        "MOSmC MOSOK MTYPE MCONF GEAR RMAX CANOWN PLIM READY").split(' ');
    for (const auto &key : requiredKeys) {
        auto missing = valid;
        missing.remove(QString::fromLatin1(key));
        QVERIFY2(!JointProtocol::validTelemetry(missing), key.constData());
    }
    for (const auto &replacement : {qMakePair(QStringLiteral("ANG"), QStringLiteral("16384")),
                                   qMakePair(QStringLiteral("GEAR"), QStringLiteral("7")),
                                   qMakePair(QStringLiteral("RMAX"), QStringLiteral("3571")),
                                   qMakePair(QStringLiteral("API"), QStringLiteral("2")),
                                   qMakePair(QStringLiteral("POS"), QStringLiteral("1.5")),
                                   qMakePair(QStringLiteral("ST"), QStringLiteral("IDLE")),
                                   qMakePair(QStringLiteral("MODE"), QStringLiteral("UNKNOWN")),
                                   qMakePair(QStringLiteral("MS"), QStringLiteral("-1")),
                                   qMakePair(QStringLiteral("MS"), QStringLiteral("4294967296")),
                                   qMakePair(QStringLiteral("MTYPE"), QStringLiteral("0")),
                                   qMakePair(QStringLiteral("MTYPE"), QStringLiteral("5")),
                                   qMakePair(QStringLiteral("PTGT"), QStringLiteral("1000000001")),
                                   qMakePair(QStringLiteral("PTGT"), QStringLiteral("-1000000001"))}) {
        auto invalid = valid;
        invalid[replacement.first] = replacement.second;
        QVERIFY2(!JointProtocol::validTelemetry(invalid), qPrintable(replacement.first + '=' + replacement.second));
    }
    for (const auto &flag : QByteArray("EN MOE START ENC SPDV MOSOK MCONF CANOWN PLIM READY").split(' ')) {
        auto invalid = valid;
        invalid[QString::fromLatin1(flag)] = QStringLiteral("2");
        QVERIFY2(!JointProtocol::validTelemetry(invalid), flag.constData());
    }
    for (qint64 position : {std::numeric_limits<qint64>::min(), std::numeric_limits<qint64>::max()}) {
        auto boundary = valid;
        boundary[QStringLiteral("POS")] = QString::number(position);
        boundary[QStringLiteral("MS")] = QStringLiteral("4294967295");
        QVERIFY(JointProtocol::validTelemetry(boundary));
    }
    for (const auto &state : QByteArray("WAIT ALIGN ZERO DARM DPROBE DSET RUN VTAL VTSW SWAL SWEEP FAULT").split(' ')) {
        auto stateSample = valid;
        stateSample[QStringLiteral("ST")] = QString::fromLatin1(state);
        QVERIFY2(JointProtocol::validTelemetry(stateSample), state.constData());
    }
    for (const auto &mode : QByteArray("OFF SPEED POSITION DIRPROBE OPEN CURRENT ARM").split(' ')) {
        auto modeSample = valid;
        modeSample[QStringLiteral("MODE")] = QString::fromLatin1(mode);
        QVERIFY2(JointProtocol::validTelemetry(modeSample), mode.constData());
    }
}

void ProtocolTests::parametersRequireCompleteValidValues()
{
    const auto valid = JointProtocol::parseFields(kParameters);
    QVERIFY(JointProtocol::validParameters(valid));
    for (const auto &key : QByteArray(
             "API TAPI CAPI NVAPI SKP SKI PPK SWIN ICC ICP IPT IRT IRATE IFRATE "
             "MTYPE MCONF GEAR POLES EDIR E0 Uoff Voff PERF RMAX PVEL VLIM SMOD "
             "PLIM PMIN PMAX CANID NODE BAUD CAL ENCRES NVCAL NVE0 IUSED").split(' ')) {
        auto missing = valid;
        missing.remove(QString::fromLatin1(key));
        QVERIFY2(!JointProtocol::validParameters(missing), key.constData());
    }
    const QList<QPair<QString, QString>> invalidValues = {
        {QStringLiteral("API"), QStringLiteral("2")},
        {QStringLiteral("SKP"), QStringLiteral("499")},
        {QStringLiteral("SKI"), QStringLiteral("10001")},
        {QStringLiteral("PPK"), QStringLiteral("56")},
        {QStringLiteral("SWIN"), QStringLiteral("30")},
        {QStringLiteral("ICC"), QStringLiteral("199")},
        {QStringLiteral("ICC"), QStringLiteral("1300")},
        {QStringLiteral("ICP"), QStringLiteral("40001")},
        {QStringLiteral("IPT"), QStringLiteral("1001")},
        {QStringLiteral("IRT"), QStringLiteral("499")},
        {QStringLiteral("IRATE"), QStringLiteral("150")},
        {QStringLiteral("IFRATE"), QStringLiteral("20100")},
        {QStringLiteral("EDIR"), QStringLiteral("0")},
        {QStringLiteral("E0"), QStringLiteral("16384")},
        {QStringLiteral("MCONF"), QStringLiteral("2")},
        {QStringLiteral("PMIN"), QStringLiteral("-1000000001")},
        {QStringLiteral("PMAX"), QStringLiteral("1000000001")},
        {QStringLiteral("ENCRES"), QStringLiteral("4096")}};
    for (const auto &replacement : invalidValues) {
        auto invalid = valid;
        invalid[replacement.first] = replacement.second;
        QVERIFY2(!JointProtocol::validParameters(invalid), qPrintable(replacement.first + '=' + replacement.second));
    }
}

void ProtocolTests::handshakeNeedsAllThreeReplies()
{
    FakeDuplex device;
    SerialSession session;
    QSignalSpy info(&session, &SerialSession::infoReceived);
    QSignalSpy parameters(&session, &SerialSession::parametersReceived);
    QSignalSpy telemetry(&session, &SerialSession::telemetryReceived);
    session.attachDevice(&device, SerialSession::Transport::Rs485, 1);
    QCOMPARE(device.writes.size(), qsizetype(1));
    QCOMPARE(requestAt(device, 0).payload, QByteArray("INFO"));
    QVERIFY(!session.ready());
    QVERIFY(!session.requestCommand("ENABLE"));
    replyTo(device, 0, kInfo);
    QCOMPARE(info.count(), 1);
    QVERIFY(!session.ready());
    QVERIFY(waitForWrites(device, 2));
    QCOMPARE(requestAt(device, 1).payload, QByteArray("PARAMS"));
    replyTo(device, 1, kParameters);
    QCOMPARE(parameters.count(), 1);
    QVERIFY(!session.ready());
    QVERIFY(waitForWrites(device, 3));
    QCOMPARE(requestAt(device, 2).payload, QByteArray("TELEM"));
    const auto request = requestAt(device, 2);
    const auto response = JointProtocol::encode(1, 2, request.sequence, kTelemetry);
    device.enqueue(response.left(9));
    QVERIFY(!session.ready());
    device.enqueue(response.mid(9));
    QVERIFY(session.ready());
    QVERIFY(session.fresh());
    QCOMPARE(telemetry.count(), 1);
    const auto fields = qvariant_cast<JointProtocol::Fields>(telemetry.first().at(0));
    QCOMPARE(fields.value(QStringLiteral("POS")), QStringLiteral("-123456789012"));
}

void ProtocolTests::handshakeRejectsInvalidReplies_data()
{
    QTest::addColumn<int>("stage");
    QTest::addColumn<QByteArray>("invalidReply");
    auto invalidInfo = kInfo;
    invalidInfo.replace("INFO API=1", "INFO API=2");
    QTest::newRow("unsupported-info-api") << 0 << invalidInfo;
    invalidInfo = kInfo;
    invalidInfo.replace("ENCRES=16384", "ENCRES=4096");
    QTest::newRow("wrong-encoder-resolution") << 0 << invalidInfo;
    QTest::newRow("incomplete-info") << 0 << QByteArray("INFO API=1 ENCRES=16384");
    invalidInfo = kInfo;
    invalidInfo.replace("UID=0123456789ABCDEF01234567", "UID=G123456789ABCDEF01234567");
    QTest::newRow("non-hexadecimal-uid") << 0 << invalidInfo;
    QTest::newRow("parameter-read-error") << 1 << QByteArray("ERR PARAMS UNAVAILABLE");
    QTest::newRow("parameter-api-missing") << 1 << QByteArray("PARAMS GEAR=6");
    QTest::newRow("parameter-fields-missing") << 1 << QByteArray("PARAMS API=1 TAPI=1 CAPI=1 NVAPI=1 GEAR=6");
    auto invalidParameters = kParameters;
    invalidParameters.replace("ICC=800", "ICC=1800");
    QTest::newRow("parameter-current-order-invalid") << 1 << invalidParameters;
    QTest::newRow("incomplete-telemetry") << 2 << QByteArray("TELEM API=1 ST=IDLE MODE=SPEED POS=12");
    auto invalidTelemetry = kTelemetry;
    invalidTelemetry.replace("ENC=1", "ENC=456");
    QTest::newRow("telemetry-boolean-invalid") << 2 << invalidTelemetry;
}

void ProtocolTests::handshakeRejectsInvalidReplies()
{
    QFETCH(int, stage);
    QFETCH(QByteArray, invalidReply);
    FakeDuplex device;
    SerialSession session;
    QSignalSpy errors(&session, &SerialSession::linkError);
    QSignalSpy ready(&session, &SerialSession::readyChanged);
    session.attachDevice(&device, SerialSession::Transport::Rs485, 1);
    const QByteArray valid[] = {kInfo, kParameters};
    for (int i = 0; i < stage; ++i) {
        QVERIFY(waitForWrites(device, i + 1));
        replyTo(device, i, valid[i]);
    }
    QVERIFY(waitForWrites(device, stage + 1));
    replyTo(device, stage, invalidReply);
    QVERIFY(!session.isOpen());
    QVERIFY(!session.ready());
    QCOMPARE(errors.count(), 1);
    for (const auto &notification : ready)
        QVERIFY(!notification.first().toBool());
    QCOMPARE(device.writes.size(), qsizetype(stage + 1));
}

void ProtocolTests::wrongAddressSequenceAndTypeDoNotAcknowledge()
{
    FakeDuplex device;
    SerialSession session;
    QVERIFY(handshake(session, device));
    QSignalSpy finished(&session, &SerialSession::commandFinished);
    QVERIFY(session.requestCommand("SPEED 100"));
    const auto request = requestAt(device, device.writes.size() - 1);
    QCOMPARE(request.payload, QByteArray("SPEED 100"));
    device.enqueue(JointProtocol::encode(2, 2, request.sequence, "OK SPEED 100"));
    device.enqueue(JointProtocol::encode(1, 2, request.sequence + 1, "OK SPEED 100"));
    device.enqueue(JointProtocol::encode(1, 1, request.sequence, "OK SPEED 100"));
    QCOMPARE(finished.count(), 0);
    QVERIFY(session.busy());
    QVERIFY(session.isOpen());
    device.enqueue(JointProtocol::encode(1, 2, request.sequence, "OK SPEED 100"));
    QCOMPARE(finished.count(), 1);
    QVERIFY(finished.first().at(1).toBool());
    device.enqueue(JointProtocol::encode(1, 2, request.sequence, "OK SPEED 100"));
    QCOMPARE(finished.count(), 1);
}

void ProtocolTests::uartAsyncLinesDoNotAcknowledge()
{
    FakeDuplex device;
    SerialSession session;
    QVERIFY(handshake(session, device, SerialSession::Transport::TextUart));
    QSignalSpy finished(&session, &SerialSession::commandFinished);
    QVERIFY(session.requestCommand("SPEED 100"));
    QCOMPARE(device.writes.constLast(), QByteArray("SPEED 100\n"));
    device.enqueue("JT ST=RUN SPEED=100\r\nSTATUS EN=1 SPD=100\r\n");
    device.enqueue("OK SPEEDLIMIT 100\r\n");
    QCOMPARE(finished.count(), 0);
    QVERIFY(session.busy());
    device.enqueue("OK SPE");
    QCOMPARE(finished.count(), 0);
    device.enqueue("ED 100\r\nJT ST=RUN\r\n");
    QCOMPARE(finished.count(), 1);
    QVERIFY(finished.first().at(1).toBool());
    QVERIFY(session.isOpen());
}

void ProtocolTests::uartCalibrationEventDoesNotConsumeReply_data()
{
    QTest::addColumn<int>("stage");
    QTest::newRow("info") << 0;
    QTest::newRow("parameters") << 1;
    QTest::newRow("initial-telemetry") << 2;
    QTest::newRow("command") << 3;
    QTest::newRow("polling-telemetry") << 4;
}

void ProtocolTests::uartCalibrationEventDoesNotConsumeReply()
{
    QFETCH(int, stage);
    FakeDuplex device;
    SerialSession session;
    QSignalSpy errors(&session, &SerialSession::linkError);
    QSignalSpy info(&session, &SerialSession::infoReceived);
    QSignalSpy parameters(&session, &SerialSession::parametersReceived);
    QSignalSpy telemetry(&session, &SerialSession::telemetryReceived);
    QSignalSpy finished(&session, &SerialSession::commandFinished);
    QSignalSpy logs(&session, &SerialSession::logMessage);
    const QByteArray replies[] = {kInfo, kParameters, kTelemetry};
    if (stage < 3) {
        session.attachDevice(&device, SerialSession::Transport::TextUart, 1);
        for (int i = 0; i < stage; ++i) {
            QVERIFY(waitForWrites(device, i + 1));
            device.enqueue(replies[i] + "\r\n");
        }
        QVERIFY(waitForWrites(device, stage + 1));
    } else {
        QVERIFY(handshake(session, device, SerialSession::Transport::TextUart));
        if (stage == 3) {
            QVERIFY(session.requestCommand("STOP"));
            QCOMPARE(device.writes.constLast(), QByteArray("STOP\n"));
        } else {
            QVERIFY(waitForWrites(device, 4));
            QCOMPARE(device.writes.constLast(), QByteArray("TELEM\n"));
        }
    }
    const auto infoCount = info.count();
    const auto parameterCount = parameters.count();
    const auto telemetryCount = telemetry.count();
    const auto logCount = logs.count();
    device.enqueue("ERR ALIGNMENT NOT ");
    device.enqueue("STABLE\r\n");
    QVERIFY(session.isOpen());
    QCOMPARE(errors.count(), 0);
    QCOMPARE(info.count(), infoCount);
    QCOMPARE(parameters.count(), parameterCount);
    QCOMPARE(telemetry.count(), telemetryCount);
    QCOMPARE(finished.count(), 0);
    QCOMPARE(logs.count(), logCount + 1);
    QVERIFY(logs.constLast().at(0).toString().contains(QStringLiteral("ERR ALIGNMENT NOT STABLE")));

    if (stage == 0) {
        device.enqueue(kInfo + "\r\n");
        QCOMPARE(info.count(), infoCount + 1);
    } else if (stage == 1) {
        device.enqueue(kParameters + "\r\n");
        QCOMPARE(parameters.count(), parameterCount + 1);
    } else if (stage == 3) {
        QVERIFY(session.busy());
        device.enqueue("OK STOP\r\n");
        QCOMPARE(finished.count(), 1);
        QVERIFY(finished.first().at(1).toBool());
    } else {
        auto faultTelemetry = kTelemetry;
        faultTelemetry.replace("ST=WAIT", "ST=FAULT");
        faultTelemetry.replace("FLT=0", "FLT=8");
        device.enqueue(faultTelemetry + "\r\n");
        QCOMPARE(telemetry.count(), telemetryCount + 1);
        const auto fields = qvariant_cast<JointProtocol::Fields>(telemetry.constLast().at(0));
        QCOMPARE(fields.value(QStringLiteral("ST")), QStringLiteral("FAULT"));
        QCOMPARE(fields.value(QStringLiteral("FLT")), QStringLiteral("8"));
        QVERIFY(session.ready());
        QVERIFY(session.fresh());
    }
    QVERIFY(session.isOpen());
    QCOMPARE(errors.count(), 0);
}

void ProtocolTests::uartCalibrationEventRequiresExactMatch()
{
    FakeDuplex device;
    SerialSession session;
    QSignalSpy errors(&session, &SerialSession::linkError);
    session.attachDevice(&device, SerialSession::Transport::TextUart, 1);
    device.enqueue("ERR ALIGNMENT NOT STABLE EXTRA\r\n");
    QVERIFY(!session.isOpen());
    QVERIFY(!session.ready());
    QCOMPARE(errors.count(), 1);
}

void ProtocolTests::commandErrorDoesNotReportSuccess()
{
    FakeDuplex device;
    SerialSession session;
    QVERIFY(handshake(session, device));
    QSignalSpy finished(&session, &SerialSession::commandFinished);
    QVERIFY(session.requestCommand("SPEED 99999"));
    replyTo(device, device.writes.size() - 1, "ERR SPEED RANGE");
    QCOMPARE(finished.count(), 1);
    QCOMPARE(finished.first().at(0).toString(), QStringLiteral("SPEED 99999"));
    QVERIFY(!finished.first().at(1).toBool());
    QCOMPARE(finished.first().at(2).toString(), QStringLiteral("ERR SPEED RANGE"));
    QVERIFY(session.isOpen());
    QVERIFY(session.busy());
    QVERIFY(!session.requestCommand("SPEED 100"));
}

void ProtocolTests::writeRemainsBusyUntilReadback()
{
    FakeDuplex device;
    SerialSession session;
    QVERIFY(handshake(session, device));
    QVERIFY(session.requestCommand("TUNE 1500 1000 20 20"));
    const qsizetype commandIndex = device.writes.size() - 1;
    QCOMPARE(requestAt(device, commandIndex).payload, QByteArray("TUNE 1500 1000 20 20"));
    QVERIFY(session.busy());
    replyTo(device, commandIndex, "OK TUNE");
    // An ACK does not make the previous telemetry/configuration current again.
    QVERIFY(session.busy());
    QVERIFY(!session.requestCommand("SPEED 100"));
    QVERIFY(waitForWrites(device, commandIndex + 2));
    QCOMPARE(requestAt(device, commandIndex + 1).payload, QByteArray("TELEM"));
    replyTo(device, commandIndex + 1, kTelemetry);
    QVERIFY(session.busy());
    QVERIFY(!session.requestCommand("SPEED 100"));
    QVERIFY(waitForWrites(device, commandIndex + 3));
    QCOMPARE(requestAt(device, commandIndex + 2).payload, QByteArray("PARAMS"));
    replyTo(device, commandIndex + 2, kParameters);
    QVERIFY(!session.busy());
    QVERIFY(session.requestCommand("SPEED 100"));
}

void ProtocolTests::stopPreemptsPendingReadback()
{
    FakeDuplex device;
    SerialSession session;
    QVERIFY(handshake(session, device));
    QVERIFY(session.requestCommand("SPEED 100"));
    const qsizetype commandIndex = device.writes.size() - 1;
    replyTo(device, commandIndex, "OK SPEED 100");
    QVERIFY(waitForWrites(device, commandIndex + 2));
    QCOMPARE(requestAt(device, commandIndex + 1).payload, QByteArray("TELEM"));
    QVERIFY(session.busy());
    session.emergencyStop();
    replyTo(device, commandIndex + 1, kTelemetry);
    QVERIFY(waitForWrites(device, commandIndex + 3));
    // The explicit STOP must take the old pending PARAMS request's place.
    QCOMPARE(requestAt(device, commandIndex + 2).payload, QByteArray("STOP"));
    replyTo(device, commandIndex + 2, "OK STOP");
    QVERIFY(session.busy());
    QVERIFY(waitForWrites(device, commandIndex + 4));
    QCOMPARE(requestAt(device, commandIndex + 3).payload, QByteArray("TELEM"));
    replyTo(device, commandIndex + 3, kTelemetry);
    QVERIFY(session.busy());
    QVERIFY(waitForWrites(device, commandIndex + 5));
    QCOMPARE(requestAt(device, commandIndex + 4).payload, QByteArray("PARAMS"));
    replyTo(device, commandIndex + 4, kParameters);
    QVERIFY(!session.busy());
}

void ProtocolTests::readonlyDisconnectDoesNotStop_data()
{
    QTest::addColumn<bool>("completeHandshake");
    QTest::newRow("while-reading-info") << false;
    QTest::newRow("after-successful-handshake") << true;
}

void ProtocolTests::readonlyDisconnectDoesNotStop()
{
    QFETCH(bool, completeHandshake);
    FakeDuplex device;
    SerialSession session;
    if (completeHandshake)
        QVERIFY(handshake(session, device));
    else
        session.attachDevice(&device, SerialSession::Transport::Rs485, 1);
    const qsizetype readWrites = device.writes.size();
    session.disconnectPort();
    QVERIFY(!session.isOpen());
    QVERIFY(!device.isOpen());
    QCOMPARE(device.writes.size(), readWrites);
    for (qsizetype i = 0; i < device.writes.size(); ++i)
        QVERIFY(requestAt(device, i).payload != "STOP");
}

void ProtocolTests::readonlyTimeoutDoesNotStop()
{
    FakeDuplex device;
    SerialSession session;
    session.attachDevice(&device, SerialSession::Transport::Rs485, 1);
    QTRY_VERIFY_WITH_TIMEOUT(!session.isOpen(), 1200);
    QCOMPARE(session.timeoutCount(), quint64(1));
    QCOMPARE(device.writes.size(), qsizetype(1));
    QCOMPARE(requestAt(device, 0).payload, QByteArray("INFO"));
}

void ProtocolTests::explicitStopIsAllowedBeforeHandshake()
{
    FakeDuplex device;
    SerialSession session;
    session.attachDevice(&device, SerialSession::Transport::Rs485, 1);
    session.emergencyStop();
    replyTo(device, 0, kInfo);
    QVERIFY(waitForWrites(device, 2));
    QCOMPARE(requestAt(device, 1).payload, QByteArray("STOP"));
}

void ProtocolTests::pendingExplicitStopIsSentOnHandshakeTimeout()
{
    FakeDuplex device;
    SerialSession session;
    session.attachDevice(&device, SerialSession::Transport::Rs485, 1);
    QCOMPARE(device.writes.size(), qsizetype(1));
    QCOMPARE(requestAt(device, 0).payload, QByteArray("INFO"));
    session.emergencyStop();
    QCOMPARE(device.writes.size(), qsizetype(1));
    QTRY_VERIFY_WITH_TIMEOUT(!session.isOpen(), 1200);
    QVERIFY(!device.isOpen());
    QCOMPARE(session.timeoutCount(), quint64(1));
    QCOMPARE(device.writes.size(), qsizetype(2));
    QCOMPARE(requestAt(device, 1).payload, QByteArray("STOP"));
    QTest::qWait(100);
    QCOMPARE(device.writes.size(), qsizetype(2));
}

void ProtocolTests::timeoutClosesAndNeverRetriesMovement()
{
    FakeDuplex device;
    SerialSession session;
    QVERIFY(handshake(session, device));
    QSignalSpy errors(&session, &SerialSession::linkError);
    QSignalSpy finished(&session, &SerialSession::commandFinished);
    QVERIFY(session.requestCommand("MOVE 123456789"));
    const qsizetype writesBeforeTimeout = device.writes.size();
    QTRY_VERIFY_WITH_TIMEOUT(!session.isOpen(), 1200);
    QVERIFY(!device.isOpen());
    QVERIFY(!session.ready());
    QVERIFY(!session.fresh());
    QCOMPARE(session.timeoutCount(), quint64(1));
    QCOMPARE(errors.count(), 1);
    QCOMPARE(finished.count(), 1);
    QVERIFY(!finished.first().at(1).toBool());
    QCOMPARE(device.writes.size(), writesBeforeTimeout + 1);
    QCOMPARE(requestAt(device, device.writes.size() - 1).payload, QByteArray("STOP"));
    int movementWrites = 0;
    for (qsizetype i = 0; i < device.writes.size(); ++i)
        movementWrites += requestAt(device, i).payload == "MOVE 123456789";
    QCOMPARE(movementWrites, 1);
    const auto finalWrites = device.writes.size();
    QTest::qWait(180);
    QCOMPARE(device.writes.size(), finalWrites);
    QVERIFY(!session.requestCommand("ENABLE"));
}

void ProtocolTests::acceptedMotionCannotMaskLinkLoss_data()
{
    QTest::addColumn<QByteArray>("ack");
    QTest::addColumn<bool>("replyToTelemetry");
    QTest::newRow("queued-start-telemetry-lost") << QByteArray("OK SPEED START QUEUED RPM=10") << false;
    QTest::newRow("queued-start-parameters-lost") << QByteArray("OK SPEED START QUEUED RPM=10") << true;
    QTest::newRow("running-speed-telemetry-lost") << QByteArray("OK SPEED 10") << false;
}

void ProtocolTests::acceptedMotionCannotMaskLinkLoss()
{
    QFETCH(QByteArray, ack);
    QFETCH(bool, replyToTelemetry);
    FakeDuplex device;
    SerialSession session;
    QVERIFY(handshake(session, device));
    QVERIFY(session.requestCommand("SPEED 10"));
    const auto index = device.writes.size() - 1;
    replyTo(device, index, ack);
    QVERIFY(waitForWrites(device, index + 2));
    QCOMPARE(requestAt(device, index + 1).payload, QByteArray("TELEM"));
    if (replyToTelemetry) {
        auto starting = kTelemetry;
        starting.replace("START=0", "START=1");
        replyTo(device, index + 1, starting);
        QVERIFY(waitForWrites(device, index + 3));
        QCOMPARE(requestAt(device, index + 2).payload, QByteArray("PARAMS"));
    }
    QTRY_VERIFY_WITH_TIMEOUT(!session.isOpen(), 1200);
    QCOMPARE(session.timeoutCount(), quint64(1));
    QCOMPARE(requestAt(device, device.writes.size() - 1).payload, QByteArray("STOP"));
    int starts = 0, stops = 0;
    for (qsizetype i = 0; i < device.writes.size(); ++i) {
        starts += requestAt(device, i).payload == "SPEED 10";
        stops += requestAt(device, i).payload == "STOP";
    }
    QCOMPARE(starts, 1);
    QCOMPARE(stops, 1);
}

void ProtocolTests::stopClearsPendingMovement()
{
    FakeDuplex device;
    SerialSession session;
    QVERIFY(handshake(session, device));
    session.requestParameters();
    const qsizetype parametersIndex = device.writes.size() - 1;
    QCOMPARE(requestAt(device, parametersIndex).payload, QByteArray("PARAMS"));
    QVERIFY(session.requestCommand("SPEED 100"));
    QCOMPARE(device.writes.size(), parametersIndex + 1);
    session.emergencyStop();
    // Complete the current half-duplex exchange, then STOP must be sent first.
    replyTo(device, parametersIndex, kParameters);
    QVERIFY(waitForWrites(device, parametersIndex + 2));
    QCOMPARE(requestAt(device, parametersIndex + 1).payload, QByteArray("STOP"));
    QSignalSpy finished(&session, &SerialSession::commandFinished);
    replyTo(device, parametersIndex + 1, "OK STOP");
    QCOMPARE(finished.count(), 1);
    QCOMPARE(finished.first().at(0).toString(), QStringLiteral("STOP"));
    QVERIFY(finished.first().at(1).toBool());
    QVERIFY(waitForWrites(device, parametersIndex + 3));
    QCOMPARE(requestAt(device, parametersIndex + 2).payload, QByteArray("TELEM"));
    replyTo(device, parametersIndex + 2, kTelemetry);
    QVERIFY(session.busy());
    QVERIFY(waitForWrites(device, parametersIndex + 4));
    QCOMPARE(requestAt(device, parametersIndex + 3).payload, QByteArray("PARAMS"));
    replyTo(device, parametersIndex + 3, kParameters);
    for (qsizetype i = 0; i < device.writes.size(); ++i)
        QVERIFY(requestAt(device, i).payload != "SPEED 100");
    QVERIFY(!session.busy());
}

void ProtocolTests::armCommandsStayInRange()
{
    using namespace JointProtocol;
    QCOMPARE(armLoadCommand(1250, 300), QByteArray("ARMLOAD 1250 300"));
    QCOMPARE(armLoadCommand(0, 0), QByteArray("ARMLOAD 0 0"));
    QCOMPARE(armLoadCommand(20000, 1000), QByteArray("ARMLOAD 20000 1000"));
    for (const auto &load : {qMakePair(-1, 0), qMakePair(20001, 0), qMakePair(0, -1), qMakePair(0, 1001)})
        QVERIFY(armLoadCommand(load.first, load.second).isEmpty());
    QCOMPARE(armMoveCommand(0), QByteArray("ARM 0"));
    QCOMPARE(armMoveCommand(-360000), QByteArray("ARM -360000"));
    QCOMPARE(armMoveCommand(360000), QByteArray("ARM 360000"));
    QVERIFY(armMoveCommand(360001).isEmpty());
    QVERIFY(armMoveCommand(-360001).isEmpty());
    // ARMSWING a b: back and forth between two targets in the ARM range.
    QCOMPARE(armSwingCommand(-30000, 30000), QByteArray("ARMSWING -30000 30000"));
    QCOMPARE(armSwingCommand(360000, -360000), QByteArray("ARMSWING 360000 -360000"));
    QCOMPARE(armSwingCommand(0, 45500), QByteArray("ARMSWING 0 45500"));
    for (const auto &swing : {qMakePair(360001, 0), qMakePair(-360001, 0), qMakePair(0, 360001), qMakePair(0, -360001)})
        QVERIFY(armSwingCommand(swing.first, swing.second).isEmpty());
    // Firmware arm_config_valid(): vmax 10..360, acc/dec 100..20000, cur 1000..40000, down 10..vmax, dump 0..2000.
    QCOMPARE(armConfigCommand(180, 1500, 3000, 6000), QByteArray("ARMCFG 180 1500 3000 6000"));
    QCOMPARE(armConfigCommand(10, 100, 100, 1000), QByteArray("ARMCFG 10 100 100 1000"));
    QCOMPARE(armConfigCommand(360, 20000, 20000, 12000), QByteArray("ARMCFG 360 20000 20000 12000"));
    QVERIFY(armConfigCommand(9, 1500, 3000, 6000).isEmpty());
    QVERIFY(armConfigCommand(361, 1500, 3000, 6000).isEmpty());
    QVERIFY(armConfigCommand(180, 99, 3000, 6000).isEmpty());
    QCOMPARE(armConfigCommand(180, 1500, 3000, 10000, 60), QByteArray("ARMCFG 180 1500 3000 10000 60"));
    QVERIFY(armConfigCommand(50, 1500, 3000, 10000, 60).isEmpty());
    QVERIFY(armConfigCommand(180, 1500, 3000, 10000, 9).isEmpty());
    QVERIFY(armConfigCommand(180, 20001, 3000, 6000).isEmpty());
    QVERIFY(armConfigCommand(180, 1500, 99, 6000).isEmpty());
    QVERIFY(armConfigCommand(180, 1500, 20001, 6000).isEmpty());
    QVERIFY(armConfigCommand(180, 1500, 3000, 999).isEmpty());
    QCOMPARE(armConfigCommand(180, 1500, 3000, 17000), QByteArray("ARMCFG 180 1500 3000 17000"));
    QCOMPARE(armConfigCommand(180, 1500, 3000, 25000), QByteArray("ARMCFG 180 1500 3000 25000"));
    QCOMPARE(armConfigCommand(180, 1500, 3000, 40000), QByteArray("ARMCFG 180 1500 3000 40000"));
    QVERIFY(armConfigCommand(180, 1500, 3000, 40001).isEmpty());
    // Six values: down = vmax, the dump load power in W (0: none).
    QCOMPARE(armConfigCommand(180, 1500, 3000, 17000, 180, 0), QByteArray("ARMCFG 180 1500 3000 17000 180 0"));
    QCOMPARE(armConfigCommand(90, 1200, 2400, 10000, 90, 2000), QByteArray("ARMCFG 90 1200 2400 10000 90 2000"));
    QCOMPARE(armConfigCommand(180, 1500, 3000, 10000, 60, 150), QByteArray("ARMCFG 180 1500 3000 10000 60 150"));
    QVERIFY(armConfigCommand(180, 1500, 3000, 10000, 180, 2001).isEmpty());
    QVERIFY(armConfigCommand(180, 1500, 3000, 10000, 0, 100).isEmpty()); // the dump power needs the descent limit
    QVERIFY(armConfigCommand(180, 1500, 3000, 40001, 180, 0).isEmpty());
    QVERIFY(armConfigCommand(180, 1500, 3000, 10000, 181, 0).isEmpty());
    for (const auto &command : {armLoadCommand(20000, 1000), armMoveCommand(-360000), armSwingCommand(-360000, -360000),
                                armConfigCommand(360, 20000, 20000, 17000, 360, 2000)})
        QVERIFY(command.size() <= MaxCommand);
    QCOMPARE(armFailureText(0), QString());
    QCOMPARE(armFailureText(1), QStringLiteral("参数不符"));
    QCOMPARE(armFailureText(2), QStringLiteral("电流不足"));
    QCOMPARE(armFailureText(3), QStringLiteral("转不动"));
    QCOMPARE(armFailureText(4), QStringLiteral("已中止"));
    QCOMPARE(armFailureText(5), QStringLiteral("数据不足"));
    QCOMPARE(armFailureText(6), QString());
}

void ProtocolTests::armTelemetryIsOptional()
{
    using namespace JointProtocol;
    // Older firmware: no ARM fields. The sample stays valid, only the arm part is absent.
    const auto old = parseFields(kTelemetry);
    QVERIFY(validTelemetry(old));
    ArmTelemetry arm;
    arm.state = 7;
    QVERIFY(!armTelemetry(old, &arm));
    QCOMPARE(arm.state, 7);
    QVERIFY(!armActive(old));

    auto moving = kTelemetry;
    moving.replace("MODE=OFF", "MODE=ARM");
    moving += " ARMST=2 ARMCALP=100 ARMOK=1 ARMANG=-12345 ARMTGT=90000 ARMVEL=-180000 ARMERR=-12 ARMSETMS=85 ARMN=17 ARMFAIL=0";
    const auto fields = parseFields(moving);
    QVERIFY(validTelemetry(fields));
    QVERIFY(armTelemetry(fields));
    QVERIFY(armTelemetry(fields, &arm));
    QCOMPARE(arm.state, int(Arm::Moving));
    QCOMPARE(arm.progress, 100);
    QVERIFY(arm.calibrated);
    QCOMPARE(arm.angle, qint64(-12345));
    QCOMPARE(arm.target, qint64(90000));
    QCOMPARE(arm.velocity, qint64(-180000));
    QCOMPARE(arm.error, qint64(-12));
    QCOMPARE(arm.settleMs, qint64(85));
    QCOMPARE(arm.moves, qint64(17));
    QCOMPARE(arm.failure, 0);
    QCOMPARE(arm.bridge, -1); // ARMBR is optional
    QVERIFY(!arm.swinging);   // so is ARMSW

    // ARMSW 1: ARMSWING goes back and forth (ARMST stays 2); the controller runs, CAN keeps it alive.
    for (const auto &value : {QStringLiteral("0"), QStringLiteral("1")}) {
        auto swinging = fields;
        swinging[QStringLiteral("ARMBR")] = QStringLiteral("2");
        swinging[QStringLiteral("ARMSW")] = value;
        QVERIFY(armTelemetry(swinging, &arm));
        QCOMPARE(arm.swinging, value == QStringLiteral("1"));
        QCOMPARE(arm.state, int(Arm::Moving));
        QVERIFY(armActive(swinging));
    }
    for (const auto &value : {QStringLiteral("2"), QStringLiteral("-1"), QStringLiteral("x")}) {
        auto invalid = fields;
        invalid[QStringLiteral("ARMSW")] = value;
        QVERIFY2(!armTelemetry(invalid), qPrintable(value));
    }
    auto swingOnly = fields;
    swingOnly[QStringLiteral("ARMST")] = QStringLiteral("0");
    swingOnly[QStringLiteral("ARMBR")] = QStringLiteral("0");
    QVERIFY(!armActive(swingOnly));
    swingOnly[QStringLiteral("ARMSW")] = QStringLiteral("1");
    QVERIFY(armActive(swingOnly));

    // ARMBR: 2 the controller runs (also a failed calibration waiting at the bottom), 1 damping brake.
    for (const auto &sample : {qMakePair(QStringLiteral("2"), QStringLiteral("2")), qMakePair(QStringLiteral("4"), QStringLiteral("2")),
                               qMakePair(QStringLiteral("0"), QStringLiteral("1")), qMakePair(QStringLiteral("0"), QStringLiteral("0")),
                               qMakePair(QStringLiteral("4"), QStringLiteral("0"))}) {
        auto bridged = fields;
        bridged[QStringLiteral("ARMST")] = sample.first;
        bridged[QStringLiteral("ARMBR")] = sample.second;
        QVERIFY(armTelemetry(bridged, &arm));
        QCOMPARE(arm.bridge, sample.second.toInt());
        QCOMPARE(armActive(bridged), sample.second == QStringLiteral("2"));
    }
    for (const auto &value : {QStringLiteral("3"), QStringLiteral("-1"), QStringLiteral("x")}) {
        auto invalid = fields;
        invalid[QStringLiteral("ARMBR")] = value;
        QVERIFY2(!armTelemetry(invalid), qPrintable(value));
    }

    for (int state = 0; state <= 5; ++state) {
        auto sample = fields;
        sample[QStringLiteral("ARMST")] = QString::number(state);
        QVERIFY(armTelemetry(sample));
        QCOMPARE(armActive(sample), (state >= 1 && state <= 3) || state == 5);
    }
    // ARMBL (gear backlash): optional; -1 = no result.
    QCOMPARE(arm.backlash, qint64(-1));
    auto measured = fields;
    measured[QStringLiteral("ARMBL")] = QStringLiteral("3012");
    measured[QStringLiteral("ARMBLSP")] = QStringLiteral("25");
    measured[QStringLiteral("ARMBLN")] = QStringLiteral("6");
    measured[QStringLiteral("ARMBLF")] = QStringLiteral("0");
    QVERIFY(armTelemetry(measured, &arm));
    QCOMPARE(arm.backlash, qint64(3012));
    QCOMPARE(arm.backlashSpread, qint64(25));
    QCOMPARE(arm.backlashStrokes, 6);
    QCOMPARE(arm.backlashFailure, 0);
    for (const auto &replacement : {qMakePair(QStringLiteral("ARMBL"), QStringLiteral("-2")),
                                   qMakePair(QStringLiteral("ARMBLSP"), QStringLiteral("x")),
                                   qMakePair(QStringLiteral("ARMBLN"), QStringLiteral("256")),
                                   qMakePair(QStringLiteral("ARMBLF"), QStringLiteral("-1"))}) {
        auto invalid = measured;
        invalid[replacement.first] = replacement.second;
        QVERIFY2(!armTelemetry(invalid), qPrintable(replacement.first + '=' + replacement.second));
    }
    auto partial = measured;
    partial.remove(QStringLiteral("ARMBLF"));
    QVERIFY(!armTelemetry(partial));
    QCOMPARE(armBacklashFailureText(1), QStringLiteral("没碰到齿面"));
    QCOMPARE(armBacklashFailureText(3), QStringLiteral("已中止"));
    QVERIFY(armBacklashFailureText(0).isEmpty() && armBacklashFailureText(4).isEmpty());
    for (const auto &key : QByteArray("ARMST ARMCALP ARMOK ARMANG ARMTGT ARMVEL ARMERR ARMSETMS ARMN ARMFAIL").split(' ')) {
        auto missing = fields;
        missing.remove(QString::fromLatin1(key));
        QVERIFY2(!armTelemetry(missing), key.constData());
        QVERIFY2(validTelemetry(missing), key.constData());
    }
    for (const auto &replacement : {qMakePair(QStringLiteral("ARMST"), QStringLiteral("6")),
                                   qMakePair(QStringLiteral("ARMST"), QStringLiteral("-1")),
                                   qMakePair(QStringLiteral("ARMCALP"), QStringLiteral("101")),
                                   qMakePair(QStringLiteral("ARMOK"), QStringLiteral("2")),
                                   qMakePair(QStringLiteral("ARMANG"), QStringLiteral("2147483648")),
                                   qMakePair(QStringLiteral("ARMSETMS"), QStringLiteral("-1")),
                                   qMakePair(QStringLiteral("ARMN"), QStringLiteral("x")),
                                   qMakePair(QStringLiteral("ARMFAIL"), QStringLiteral("256"))}) {
        auto invalid = fields;
        invalid[replacement.first] = replacement.second;
        QVERIFY2(!armTelemetry(invalid), qPrintable(replacement.first + '=' + replacement.second));
    }
}

void ProtocolTests::armParametersAreOptional()
{
    const auto old = JointProtocol::parseFields(kParameters);
    QVERIFY(JointProtocol::validParameters(old));
    const auto withArm = JointProtocol::parseFields(kParameters +
        " ARMLOADG=1250 ARMLOADMM=300 ARMG=2100 ARMGC=-35 ARMDOWN=-1234 ARMFP=120 ARMFN=110 ARMB=2 "
        "ARMJ=4500 ARMKT=5100 ARMVMAX=180 ARMACC=1500 ARMDEC=3000 ARMCUR=6000 ARMVDN=60 ARMIMAX=17000 ARMDUMP=200");
    QVERIFY(JointProtocol::validParameters(withArm));
    auto partial = withArm;
    partial.remove(QStringLiteral("ARMKT"));
    partial.remove(QStringLiteral("ARMCUR"));
    QVERIFY(JointProtocol::validParameters(partial));
}

void ProtocolTests::armMotionIsLocalAndStoppedOnClose()
{
    FakeDuplex device;
    SerialSession session;
    QVERIFY(handshake(session, device));
    QSignalSpy finished(&session, &SerialSession::commandFinished);
    // ARMLOG answers with its record line instead of an OK line.
    QVERIFY(session.requestCommand("ARMLOG"));
    auto index = device.writes.size() - 1;
    replyTo(device, index, "ARMLOG N=0");
    QCOMPARE(finished.count(), 1);
    QVERIFY(finished.last().at(1).toBool());
    QVERIFY(waitForWrites(device, index + 2));
    replyTo(device, index + 1, kTelemetry);
    QVERIFY(waitForWrites(device, index + 3));
    replyTo(device, index + 2, kParameters);
    QVERIFY(!session.busy());

    // "OK ARMCAL ..." must not acknowledge ARM.
    QVERIFY(session.requestCommand("ARM 90000"));
    index = device.writes.size() - 1;
    QCOMPARE(requestAt(device, index).payload, QByteArray("ARM 90000"));
    device.enqueue(JointProtocol::encode(1, 2, requestAt(device, index).sequence, "OK ARMCAL STARTED\r\nOK ARM TARGET=90000"));
    QCOMPARE(finished.count(), 2);
    QVERIFY(finished.last().at(1).toBool());
    QCOMPARE(finished.last().at(2).toString(), QStringLiteral("OK ARM TARGET=90000"));
    QVERIFY(waitForWrites(device, index + 2));
    auto moving = kTelemetry;
    moving.replace("ST=WAIT", "ST=RUN").replace("MODE=OFF", "MODE=ARM").replace("EN=0", "EN=1").replace("MOE=0", "MOE=1");
    moving += " ARMST=2 ARMCALP=100 ARMOK=1 ARMANG=1000 ARMTGT=90000 ARMVEL=180000 ARMERR=0 ARMSETMS=0 ARMN=0 ARMFAIL=0";
    replyTo(device, index + 1, moving);
    QVERIFY(waitForWrites(device, index + 3));
    replyTo(device, index + 2, kParameters);
    QVERIFY(!session.busy());

    // Arm motion started by this session is stopped when it closes, like any local motion.
    const auto before = device.writes.size();
    session.disconnectPort();
    QCOMPARE(device.writes.size(), before + 1);
    QCOMPARE(requestAt(device, before).payload, QByteArray("STOP"));
}

void ProtocolTests::armSwingIsLocalAndStoppedOnClose()
{
    FakeDuplex device;
    SerialSession session;
    QVERIFY(handshake(session, device));
    QSignalSpy finished(&session, &SerialSession::commandFinished);
    // "OK ARM ..." must not acknowledge ARMSWING.
    QVERIFY(session.requestCommand("ARMSWING -30000 30000"));
    const auto index = device.writes.size() - 1;
    QCOMPARE(requestAt(device, index).payload, QByteArray("ARMSWING -30000 30000"));
    device.enqueue(JointProtocol::encode(1, 2, requestAt(device, index).sequence, "OK ARM TARGET=-30000\r\nOK ARMSWING A=-30000 B=30000"));
    QCOMPARE(finished.count(), 1);
    QVERIFY(finished.last().at(1).toBool());
    QCOMPARE(finished.last().at(2).toString(), QStringLiteral("OK ARMSWING A=-30000 B=30000"));
    QVERIFY(waitForWrites(device, index + 2));
    auto swinging = kTelemetry;
    swinging.replace("ST=WAIT", "ST=RUN").replace("MODE=OFF", "MODE=ARM").replace("EN=0", "EN=1").replace("MOE=0", "MOE=1");
    swinging += " ARMST=2 ARMCALP=100 ARMOK=1 ARMANG=1000 ARMTGT=-30000 ARMVEL=-180000 ARMERR=0 ARMSETMS=0 ARMN=0 ARMFAIL=0 ARMBR=2 ARMSW=1";
    replyTo(device, index + 1, swinging);
    QVERIFY(waitForWrites(device, index + 3));
    replyTo(device, index + 2, kParameters);
    QVERIFY(!session.busy());

    // A swing started by this session is stopped when it closes, like any local motion.
    const auto before = device.writes.size();
    session.disconnectPort();
    QCOMPARE(device.writes.size(), before + 1);
    QCOMPARE(requestAt(device, before).payload, QByteArray("STOP"));
}

QTEST_GUILESS_MAIN(ProtocolTests)
#include "tst_protocol.moc"
