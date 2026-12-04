#include "devicesession.h"

#include <QCommandLineParser>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QTextStream>
#include <QTimer>
#include <algorithm>
#include <functional>

namespace {
QJsonObject jsonFields(const JointProtocol::Fields &fields)
{
    QJsonObject result;
    // Preserve all protocol integers, including signed 64-bit positions, exactly.
    for (auto it = fields.cbegin(); it != fields.cend(); ++it)
        result.insert(it.key(), it.value());
    return result;
}

bool isStationary(const JointProtocol::Fields &fields)
{
    return fields.value("ST") == "WAIT" && fields.value("EN") == "0" &&
        fields.value("MOE") == "0" && fields.value("START") == "0" &&
        fields.value("CANOWN") == "0";
}

QJsonObject intervalStats(const QVector<qint64> &intervals)
{
    QJsonObject result;
    result.insert("count", intervals.size());
    if (intervals.isEmpty()) return result;
    auto sorted = intervals;
    std::sort(sorted.begin(), sorted.end());
    qint64 total = 0;
    QJsonArray samples;
    for (const auto interval : intervals) {
        total += interval;
        samples.append(interval);
    }
    result.insert("minimum", sorted.first());
    result.insert("maximum", sorted.last());
    result.insert("mean", double(total) / intervals.size());
    result.insert("p95", sorted.at((sorted.size() - 1) * 95 / 100));
    result.insert("samples", samples);
    return result;
}
} // namespace

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    QCoreApplication::setApplicationName(QStringLiteral("joint_link_check"));
    QCommandLineParser parser;
    parser.setApplicationDescription(QStringLiteral("Static joint link acceptance check; optional checks never enable the motor"));
    parser.addHelpOption();
    parser.addOption({"port", "Serial port or CANable2 port, for example /dev/ttyUSB0 or /dev/ttyACM1", "port"});
    parser.addOption({"transport", "Transport: uart, rs485 or can", "transport", "uart"});
    parser.addOption({"node", "RS485 address (1..247) or CAN node (1..127)", "node", "1"});
    parser.addOption({"seconds", "Sampling duration after handshake (1..3600 seconds)", "seconds", "30"});
    parser.addOption({"output", "Absolute path of the JSON result", "path"});
    parser.addOption({"stop-check", "Send STOP once only when the first and current samples confirm stationary state"});
    parser.addOption({"parameter-check", "Write the current PVEL value once, then verify parameter readback without saving flash"});
    parser.process(app);

    const auto port = parser.value("port").trimmed();
    const auto transportName = parser.value("transport").toLower();
    const auto output = parser.value("output");
    bool validNode = false, validSeconds = false;
    const int node = parser.value("node").toInt(&validNode);
    const int seconds = parser.value("seconds").toInt(&validSeconds);
    const bool can = transportName == "can";
    QTextStream error(stderr);
    if (port.isEmpty() || !QFileInfo(output).isAbsolute() ||
        (transportName != "uart" && transportName != "rs485" && !can) ||
        !validNode || node < 1 || node > (can ? 127 : 247) || !validSeconds || seconds < 1 || seconds > 3600) {
        error << "Required: --port /dev/ttyUSB0 --transport uart|rs485|can --node 1 "
                 "--seconds 30 --output <absolute-json-path> [--stop-check]\n";
        return 2;
    }
    if (!QDir().mkpath(QFileInfo(output).absolutePath())) {
        error << "Cannot create output directory: " << QFileInfo(output).absolutePath() << '\n';
        return 2;
    }

    DeviceSession session;
    QElapsedTimer clock;
    QTimer monitor, deadline;
    monitor.setInterval(20);
    deadline.setSingleShot(true);
    const bool stopRequested = parser.isSet("stop-check");
    const bool parameterRequested = parser.isSet("parameter-check");
    bool parameterSent=false, parameterAck=false, parameterVerified=false;
    QByteArray parameterCommand;
    JointProtocol::Fields parameterBefore,parameterAfter;
    bool finishing = false, handshakeComplete = false;
    bool stopDecided = false, stopSent = false, stopAck = false;
    bool stopTelemetrySeen = false, stopParametersSeen = false, stopConfirmed = false;
    bool finalReadRequested = false;
    QString stopStatus = stopRequested ? QStringLiteral("pending") : QStringLiteral("not_requested");
    QString stopReason, stopReply;
    qint64 stopSentAt = -1, stopAckAt = -1, stopWireCount = 0;
    qint64 firstHostMs = -1, lastHostMs = -1;
    qint64 lastProgress=0;
    quint32 firstDeviceMs = 0, lastDeviceMs = 0;
    qint64 infoCount = 0, parameterCount = 0, telemetryCount = 0, finalReadBaseline = 0;
    quint64 timeouts = 0, badFrames = 0;
    QVector<qint64> hostIntervals, deviceIntervals;
    JointProtocol::Fields firstInfo, lastInfo, firstParameters, lastParameters;
    JointProtocol::Fields firstTelemetry, lastTelemetry, stopTelemetry;
    const auto startedUtc = QDateTime::currentDateTimeUtc();
    clock.start();

    std::function<void(bool, const QString &, int)> finish;
    finish = [&](bool success, const QString &reason, int exitCode) {
        if (finishing) return;
        finishing = true;
        // Signal handlers run inside SerialSession transitions. Close only after they return.
        QTimer::singleShot(0, &app, [&, success, reason, exitCode] {
            monitor.stop();
            deadline.stop();
            const bool freshAtEnd = session.fresh();
            session.disconnectPort();
            if (stopRequested && stopStatus == "pending") {
                stopStatus = stopSent ? QStringLiteral("failed") : QStringLiteral("skipped");
                stopReason = reason.isEmpty() ? QStringLiteral("Check ended before STOP verification") : reason;
            }
            const qint64 sampleDuration = firstHostMs >= 0 ? lastHostMs - firstHostMs : 0;
            QJsonObject result{
                {"schema_version", 1}, {"success", success}, {"failure_reason", reason},
                {"started_utc", startedUtc.toString(Qt::ISODateWithMs)},
                {"finished_utc", QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs)},
                {"port", port}, {"transport", transportName}, {"node", node},
                {"baud", can ? 500000 : 115200},
                {"requested_sample_seconds", seconds},
                {"elapsed_ms", clock.elapsed()}, {"handshake_complete", handshakeComplete},
                {"fresh_at_end", freshAtEnd}, {"disconnected", !session.isOpen()},
                {"telemetry_count", telemetryCount}, {"sample_duration_ms", sampleDuration},
                {"measured_hz", sampleDuration > 0 ? (telemetryCount - 1) * 1000.0 / sampleDuration : 0.0},
                {"device_ms_first", telemetryCount ? QString::number(firstDeviceMs) : QString()},
                {"device_ms_last", telemetryCount ? QString::number(lastDeviceMs) : QString()},
                {"host_intervals_ms", intervalStats(hostIntervals)},
                {"device_intervals_ms", intervalStats(deviceIntervals)},
                {"timeout_count", qint64(timeouts)}, {"frame_error_count", qint64(badFrames)},
                {"info", QJsonObject{{"response_count", infoCount}, {"first", jsonFields(firstInfo)},
                                     {"last", jsonFields(lastInfo)}, {"read_policy", "handshake_only"}}},
                {"parameters", QJsonObject{{"response_count", parameterCount}, {"first", jsonFields(firstParameters)},
                                           {"last", jsonFields(lastParameters)},
                                           {"final_read_completed", finalReadRequested && parameterCount > finalReadBaseline}}},
                {"telemetry_first", jsonFields(firstTelemetry)}, {"telemetry_last", jsonFields(lastTelemetry)},
                {"parameter_check", QJsonObject{{"requested",parameterRequested},{"command",QString::fromLatin1(parameterCommand)},
                    {"sent",parameterSent},{"acknowledged",parameterAck},{"verified",parameterVerified},
                    {"before",jsonFields(parameterBefore)},{"after",jsonFields(parameterAfter)}}},
                {"stop_check", QJsonObject{{"requested", stopRequested}, {"status", stopStatus},
                                           {"reason", stopReason}, {"sent_count", stopWireCount},
                                           {"sent_at_ms", stopSentAt}, {"ack_at_ms", stopAckAt},
                                           {"reply", stopReply}, {"acknowledged", stopAck},
                                           {"telemetry_readback", stopTelemetrySeen},
                                           {"parameter_readback", stopParametersSeen},
                                           {"confirmed_stationary", stopConfirmed},
                                           {"telemetry", jsonFields(stopTelemetry)}}}
            };
            QSaveFile file(output);
            int finalExit = exitCode;
            if (!file.open(QIODevice::WriteOnly)) {
                error << "Cannot open JSON result: " << file.errorString() << '\n';
                finalExit = 3;
            } else {
                const auto data = QJsonDocument(result).toJson(QJsonDocument::Indented);
                if (file.write(data) != data.size() || !file.commit()) {
                    error << "Cannot save JSON result: " << file.errorString() << '\n';
                    finalExit = 3;
                }
            }
            error << (finalExit == 0 ? "PASS: " : "FAIL: ") << reason << " (" << telemetryCount
                  << " telemetry samples), result: " << output << '\n';
            error.flush();
            app.exit(finalExit);
        });
    };

    QObject::connect(&session, &DeviceSession::logMessage, &app, [&](const QString &line) {
        if (line == QStringLiteral("发送  STOP")) {
            ++stopWireCount;
            stopSentAt = clock.elapsed();
        }
        error << clock.elapsed() << " ms  " << line << '\n';
        error.flush();
    });
    QObject::connect(&session, &DeviceSession::linkError, &app, [&](const QString &reason) {
        finish(false, reason, 1);
    });
    QObject::connect(&session, &DeviceSession::opened, &app, [&](bool open) {
        if (!open && !finishing) finish(false, QStringLiteral("Device connection closed unexpectedly"), 1);
    });
    QObject::connect(&session, &DeviceSession::countersChanged, &app, [&](quint64 count, quint64 frames) {
        timeouts = count;
        badFrames = frames;
    });
    QObject::connect(&session, &DeviceSession::infoReceived, &app, [&](const JointProtocol::Fields &fields) {
        if (!infoCount++) firstInfo = fields;
        lastInfo = fields;
    });
    QObject::connect(&session, &DeviceSession::parametersReceived, &app, [&](const JointProtocol::Fields &fields) {
        if (!parameterCount++) firstParameters = fields;
        lastParameters = fields;
        if(parameterAck&&!parameterVerified) {
            parameterAfter=fields;
            for(const auto key:{"PVEL","SKP","SKI","PPK","SWIN","ICC","ICP","IPT","IRT","IRATE","IFRATE",
                    "MTYPE","PERF","VLIM","SMOD","PLIM","PMIN","PMAX","NVPARAM","CFGDIRTY","NVCAL","NVE0","E0","PROFILE","NVSEQ"}) {
                if(parameterBefore.value(key)!=fields.value(key)) {
                    finish(false,QStringLiteral("Parameter readback changed %1 after same-value write").arg(key),1);return;
                }
            }
            parameterVerified=true;
        }
        if (stopAck && stopTelemetrySeen) stopParametersSeen = true;
    });
    QObject::connect(&session, &DeviceSession::telemetryReceived, &app, [&](const JointProtocol::Fields &fields) {
        const qint64 now = clock.elapsed();
        const quint32 deviceMs = fields.value("MS").toUInt();
        if (!telemetryCount++) {
            firstTelemetry = fields;
            firstHostMs = now;
            firstDeviceMs = deviceMs;
            handshakeComplete = session.ready();
            if (stopRequested && !isStationary(fields)) {
                stopDecided = true;
                stopStatus = QStringLiteral("skipped");
                stopReason = QStringLiteral("First telemetry did not confirm WAIT, EN=0, MOE=0, START=0, CANOWN=0");
            }
        } else {
            hostIntervals.append(now - lastHostMs);
            deviceIntervals.append(quint32(deviceMs - lastDeviceMs));
        }
        lastHostMs = now;
        lastDeviceMs = deviceMs;
        lastTelemetry = fields;
        if (stopAck && !stopTelemetrySeen) {
            stopTelemetry = fields;
            stopTelemetrySeen = true;
        }
    });
    QObject::connect(&session, &DeviceSession::commandFinished, &app,
                     [&](const QString &command, bool ok, const QString &reply) {
        if(parameterSent&&command.toLatin1()==parameterCommand) {
            if(!ok){finish(false,QStringLiteral("Same-value PVEL write failed: %1").arg(reply),1);return;}
            parameterAck=true;return;
        }
        if (command != "STOP" || !stopSent) {
            finish(false, QStringLiteral("Unexpected write-command completion: %1").arg(command), 1);
            return;
        }
        stopReply = reply;
        if (!ok) {
            stopStatus = QStringLiteral("failed");
            stopReason = QStringLiteral("STOP was not acknowledged: %1").arg(reply);
            finish(false, stopReason, 1);
            return;
        }
        stopAck = true;
        stopAckAt = clock.elapsed();
    });
    QObject::connect(&monitor, &QTimer::timeout, &app, [&] {
        if (finishing || firstHostMs < 0) return;
        const auto sampledMs = clock.elapsed() - firstHostMs;
        if(sampledMs-lastProgress>=60000) {
            lastProgress=sampledMs;
            error<<sampledMs/1000<<" s: samples="<<telemetryCount<<" timeouts="<<timeouts<<" frame_errors="<<badFrames<<'\n';error.flush();
        }
        if(parameterRequested&&!parameterVerified) {
            if(parameterSent||session.busy())return;
            qint64 value=0;
            if(!isStationary(firstTelemetry)||!isStationary(lastTelemetry)||!session.fresh()||
                    lastTelemetry.value("FLT")!="0"||lastTelemetry.value("MCONF")!="1"||
                    !JointProtocol::integer(lastParameters,"PVEL",&value)||value<1||value>lastParameters.value("RMAX").toInt()) {
                finish(false,QStringLiteral("Same-value parameter check requires confirmed stationary device and valid PVEL"),1);return;
            }
            parameterBefore=lastParameters;parameterCommand="PVEL "+QByteArray::number(value);parameterSent=true;
            if(!session.requestCommand(parameterCommand))finish(false,QStringLiteral("Session refused same-value parameter check"),1);
            return;
        }
        if (stopRequested && !stopDecided && sampledMs >= qMax(0, seconds * 1000 - 1000)) {
            stopDecided = true;
            if (!isStationary(lastTelemetry) || !session.fresh() || session.busy()) {
                stopStatus = QStringLiteral("skipped");
                stopReason = QStringLiteral("State before STOP did not confirm a fresh, stationary, unowned device");
            } else {
                // Unlike emergencyStop(), this does not arm a close-time STOP fallback.
                // Thus a failed or timed-out STOP is never resent by this tool.
                stopSent = true;
                if (!session.requestCommand("STOP")) {
                    stopSent = false;
                    stopSentAt = -1;
                    stopStatus = QStringLiteral("failed");
                    stopReason = QStringLiteral("Session refused the single STOP request");
                    finish(false, stopReason, 1);
                    return;
                }
            }
        }
        if (stopSent && stopAck && stopTelemetrySeen && stopParametersSeen && !session.busy() && !stopConfirmed) {
            if (!isStationary(stopTelemetry) || !isStationary(lastTelemetry)) {
                stopStatus = QStringLiteral("failed");
                stopReason = QStringLiteral("STOP readback did not confirm stationary state");
                finish(false, stopReason, 1);
                return;
            }
            stopConfirmed = true;
            stopStatus = QStringLiteral("passed");
        }
        if (sampledMs < seconds * 1000 || (stopSent && !stopConfirmed)) return;
        if (!finalReadRequested) {
            if (!session.fresh() || session.busy()) return;
            finalReadRequested = true;
            finalReadBaseline = parameterCount;
            session.requestParameters();
        } else if (parameterCount > finalReadBaseline && !session.busy()) {
            if(stopRequested&&!stopConfirmed)finish(false,QStringLiteral("Sampling ended without the requested STOP verification"),1);
            else if(timeouts||badFrames)finish(false,QStringLiteral("Sampling observed timeouts or invalid frames"),1);
            else finish(true, {}, 0);
        }
    });
    QObject::connect(&deadline, &QTimer::timeout, &app, [&] {
        finish(false, QStringLiteral("Overall deadline exceeded before sampling and readbacks completed"), 1);
    });

    QTimer::singleShot(0, &app, [&] {
        deadline.start((seconds + 5) * 1000);
        monitor.start();
        const auto transport = transportName == "uart" ? DeviceSession::Transport::TextUart : DeviceSession::Transport::Rs485;
        const bool accepted = can ? session.openCan(port, node) :
            session.openPort(port, 115200, transport, quint8(node));
        if (!accepted && !finishing)
            finish(false, QStringLiteral("Could not open selected adapter"), 1);
    });
    return app.exec();
}
