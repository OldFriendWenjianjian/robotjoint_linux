#pragma once

#include "canframe.h"
#include "canopen.h"
#include "protocol.h"

#include <QElapsedTimer>
#include <QList>
#include <QObject>
#include <QTimer>
#include <functional>
#include <optional>

class SlcanBus;


// CANopen master for one joint, following firmware/CANOPEN.md.
// Motion: NMT, CiA 402 controlword/statusword, 0x6060, RPDO1 (PP) and RPDO2 (PV),
// refreshed every 50 ms while the drive is enabled. Queries and parameter
// commands: framed text requests through the 0x2020 domain (segmented SDO).
// Live telemetry: TPDO1-3 merged into the ~2 Hz TELEM read over 0x2020.
// Swing-arm commands (firmware/ARM.md) go raw over 0x2020; while TELEM reports arm
// motion (ARMST 1..3) an expedited read of 0x2021 every 200 ms keeps it alive.
class CanSession : public QObject {
    Q_OBJECT
public:
    explicit CanSession(QObject *parent = nullptr);
    ~CanSession() override;

    // The return value accepts asynchronous adapter opening; opened reports completion.
    bool open(const QString &port, int node);
    void disconnectPort();
    bool isOpen() const { return m_open; }
    bool ready() const { return m_ready; }
    bool busy() const;
    bool fresh() const;
    quint64 timeoutCount() const { return m_timeouts; }
    // Same text commands as the RS485 session. Motion verbs are translated to CiA 402.
    bool requestCommand(const QByteArray &command);
    void requestParameters();
    void emergencyStop();

    // Deterministic transport injection for tests; no hardware is opened.
    void attachTransport(std::function<bool(const CanFrame &)> send, std::function<void()> close, int node);
    void receiveFrame(const CanFrame &frame);

    // Automatic reopening after a link failure. Tests replace the adapter lookup and the opening.
    struct ReconnectHooks {
        std::function<CanAdapterRef(const CanAdapterRef &previous)> find;      // empty port: adapter not visible
        std::function<bool(SlcanBus &bus, const QString &port)> openBus;
        int delayMs = 1000;
        int attempts = 5;
    };
    void setReconnectHooks(ReconnectHooks hooks);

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
    // Attempt n of total while reopening the adapter after a link failure; 0 when that ended.
    void reconnecting(int attempt, int total);

private:
    struct SdoResult { bool ok = false; quint32 value = 0; quint32 abort = 0; QByteArray data; };
    using SdoDone = std::function<void(const SdoResult &)>;
    enum class SdoKind { Read, Write, Exchange };
    enum class Priority { Stop, Control, Command, Poll };
    struct SdoJob {
        SdoKind kind = SdoKind::Read;
        Priority priority = Priority::Poll;
        quint16 index = 0;
        quint8 sub = 0;
        int size = 0;
        quint32 value = 0;
        QByteArray payload;
        QByteArray text;
        SdoDone done;
        int flow = 0;          // non-zero: belongs to one command and dies with it
        bool requeue = false;  // read-only work resumed after a STOP preempts it
    };
    enum class SdoPhase { Idle, Expedited, DownloadInit, DownloadSegment, UploadInit, UploadSegment, Delay };
    struct Wait {
        std::function<bool()> done, failed;
        std::function<void()> onDone;
        std::function<void(bool timedOut)> onFail;
        qint64 deadline = 0;
        int flow = 0;
    };

    qint64 now() const { return m_clock.elapsed(); }
    bool selectNode(int node);
    void startIdentification();
    void identified();
    // recoverable: a link problem that reopening the adapter can cure (not a refused or wrong device).
    void fail(const QString &message, bool recoverable = false);
    void teardown();
    bool openBus(const QString &port);
    void reconnectNow();
    void endReconnect();
    void logCanCounters(const JointProtocol::Fields &fields);
    void setReady(bool ready);
    void countBadFrame();
    void emitCounters();
    bool transmit(quint32 id, const QByteArray &data);
    void sendNmt(quint8 command);
    void tick();
    void watchdog();

    // SDO client: one transaction at a time, priority ordered.
    void read(quint16 index, quint8 sub, int size, Priority priority, int flow, SdoDone done, bool requeue = false);
    void write(quint16 index, quint8 sub, int size, quint32 value, Priority priority, int flow, SdoDone done = {});
    void exchange(const QByteArray &text, Priority priority, int flow, bool requeue, SdoDone done);
    void query(const QByteArray &text, Priority priority, bool readback = false);
    void submit(SdoJob job);
    void pumpSdo();
    void beginJob();
    void sendSdo(const QByteArray &data);
    void delaySdo(const QByteArray &data, SdoPhase phase);
    void sdoTimeout();
    void receiveSdo(const QByteArray &data);
    void downloadSegment();
    void retryExchange(const QString &reason);
    void restartSdo();
    void finishJob(const SdoResult &result);
    void preemptSdo();
    bool queued(const QByteArray &text) const;
    bool readPending(quint16 index) const;
    bool decodeReply(const QByteArray &bytes, quint16 sequence, QByteArray *payload);

    // Device data.
    void receiveStatus(quint16 statusword, std::optional<qint8> mode);
    void receiveQuery(const QByteArray &text, const QByteArray &line, bool readback);
    void emitTelemetry();
    JointProtocol::Fields mergedTelemetry() const;
    CanOpen::DriveState state() const { return CanOpen::driveState(m_statusword); }
    qint64 actualCounts() const;

    // CiA 402 control.
    void sendControlPdo();
    void sendDisablePdo(quint16 controlword);
    void waitFor(std::function<bool()> done, int timeoutMs, std::function<void()> onDone,
                 std::function<void(bool timedOut)> onFail, std::function<bool()> failed = {});
    void checkWait();
    void beginCommand(const QByteArray &text, const QByteArray &verb);
    void dispatch(const QByteArray &verb, const QList<QByteArray> &words);
    void runSpeed(qint64 rpm);
    void runPosition(qint64 counts, bool relative);
    void runHold();
    void runReset();
    void runMotor(qint64 model);
    void runText(const QByteArray &command);
    void enable(qint8 mode, std::function<void()> next);
    void enableStep(int flow, CanOpen::DriveState expected, std::function<void()> next);
    void enableFailed(const QByteArray &reply);
    void ensureMode(qint8 mode, std::function<void()> next);
    void setpoint(qint32 target, qint64 counts, bool enabledNow);
    void finishCommand(bool ok, const QByteArray &reply);
    void startReadback();
    // arm: also end swing-arm motion through 0x2020 (see stopArm), even before TELEM reports it.
    void startStop(bool arm = false);
    void checkStop();
    void stopConfirmed();
    void releaseControl(const QString &reason);

    // Swing-arm motion started over 0x2020 (local motion, drive in Switch On Disabled).
    void setArmActive(bool active);
    void armKeepAlive();
    void stopArm();

    SlcanBus *m_bus;
    std::function<bool(const CanFrame &)> m_send;
    std::function<void()> m_close;
    quint8 m_node = 1;
    bool m_open = false, m_opening = false, m_closing = false, m_ready = false, m_started = false;
    QElapsedTimer m_clock;
    QTimer m_tick, m_sdoTimer, m_reconnectTimer;
    ReconnectHooks m_hooks;
    CanAdapterRef m_adapter;
    bool m_autoReconnect = false;
    int m_reconnectAttempt = 0;
    QString m_canCounters;
    bool m_guardAdoption = false; // opened by an automatic reconnect: running motion is stopped, never adopted
    QString m_lastUid;            // the node seen before a link loss
    quint64 m_timeouts = 0, m_badFrames = 0;
    int m_heartbeatMs = 1000;
    qint64 m_openedAt = 0, m_lastHeartbeat = -1, m_lastPdo = -1, m_lastTpdo1 = -1, m_lastNmtStart = -1;

    QList<SdoJob> m_queue;
    SdoJob m_job;
    SdoPhase m_phase = SdoPhase::Idle, m_resume = SdoPhase::Idle;
    QByteArray m_request, m_delayed, m_upload;
    int m_attempt = 0, m_segment = 0;
    qsizetype m_offset = 0, m_expected = 0;
    quint8 m_toggle = 0;
    quint16 m_sequence = 0;
    qint64 m_replyDeadline = 0;

    JointProtocol::Fields m_telemetry, m_parameters;
    bool m_haveInfo = false, m_haveParameters = false;
    qint64 m_lastTelemetry = -1, m_lastEmit = -1, m_msClock = 0;
    quint32 m_msBase = 0;
    bool m_pdoSinceEmit = false, m_holdEmit = false;
    int m_gear = 0;
    quint16 m_statusword = 0;
    qint8 m_modeDisplay = 0;
    qint32 m_actualPosition = 0, m_velocity = 0;
    qint16 m_current = 0, m_mosTemperature = 0;
    quint16 m_busVoltage = 0, m_errorCode = 0;
    quint32 m_faults = 0;
    quint64 m_statusCount = 0;
    bool m_haveStatus = false, m_haveTpdo2 = false, m_haveTpdo3 = false;

    quint16 m_controlword = 0;
    qint8 m_mode = CanOpen::Mode::ProfilePosition;
    qint32 m_targetPosition = 0, m_targetVelocity = 0;
    bool m_halt = false, m_keepAlive = false, m_controlled = false;

    QByteArray m_commandText, m_commandVerb;
    bool m_commandActive = false;
    int m_readbacks = 0;
    int m_flow = 0;
    std::optional<Wait> m_wait;
    bool m_stopping = false, m_fallback = false, m_stopReading = false;
    qint64 m_stopDeadline = 0, m_restartAt = -1;
    quint64 m_stopStatus = 0;

    QTimer m_armTimer;
    bool m_armActive = false, m_armStopPending = false, m_armStopFailed = false;
};
