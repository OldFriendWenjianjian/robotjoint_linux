#include "cansession.h"
#include "slcanbus.h"

#include <QSignalBlocker>
#include <cstdlib>
#include <limits>

using namespace CanOpen;

namespace {
constexpr int TickMs = 50;              // RPDO refresh while enabled (firmware control timeout 300 ms)
constexpr int SdoResponseMs = 300;      // per request frame; replies may be queued up to 250 ms
constexpr int SdoRetries = 2;
constexpr int SdoBusyPollMs = 5;        // 0x2020 console still executing (abort 0x08000022)
constexpr int ReplyWaitMs = 1500;
constexpr int TelemetryPeriodMs = 500;  // TELEM over 0x2020, at most 2 Hz
constexpr int EmitPeriodMs = 100;       // merged telemetry to the UI, same rate as RS485
constexpr int PdoFreshMs = 500;
constexpr int TelemetryFreshMs = 2500;
constexpr int StateStepMs = 1000;
constexpr int EnableMs = 11000;         // firmware gives up enabling (calibration) after 10 s
constexpr int SetpointMs = 500;
constexpr int StopConfirmMs = 300;
constexpr int StopFallbackMs = 700;
constexpr int NmtRestartMs = 20;
constexpr int ResetMs = 5000;          // Fault Reset with FLT != 0 restarts the MCU
constexpr int ArmKeepAliveMs = 200;     // ARM.md §4/§6: arm motion over 0x2020 stops after 1.5 s without SDO
constexpr qint64 PositionLimit = 1000000000;

bool armMotionVerb(const QByteArray &verb)
{ return verb == "ARM" || verb == "ARMCAL" || verb == "ARMHOLD" || verb == "ARMSWING" || verb == "ARMBL" ||
         verb == "IFSPEED"; }

quint8 byteAt(const QByteArray &data, int at) { return quint8(data.at(at)); }
quint16 le16(const QByteArray &data, int at) { return quint16(byteAt(data, at) | (quint16(byteAt(data, at + 1)) << 8)); }
quint32 le32(const QByteArray &data, int at) { return quint32(le16(data, at)) | (quint32(le16(data, at + 2)) << 16); }
void put16(QByteArray &data, int at, quint16 value)
{
    data[at] = char(value & 0xff);
    data[at + 1] = char(value >> 8);
}
void put32(QByteArray &data, int at, quint32 value)
{
    put16(data, at, quint16(value & 0xffff));
    put16(data, at + 2, quint16(value >> 16));
}
QString sdoObject(quint16 index, quint8 sub)
{
    return QStringLiteral("0x%1:%2").arg(index, 4, 16, QLatin1Char('0')).arg(sub, 2, 16, QLatin1Char('0'));
}
QByteArray hex32(quint32 value)
{
    return QByteArray("0x") + QByteArray::number(value, 16).rightJustified(8, '0').toUpper();
}
QByteArray sdoError(quint16 index, quint32 abort)
{
    return "ERR SDO " + QByteArray::number(index, 16).toUpper() + " ABORT " + hex32(abort);
}
}

CanSession::CanSession(QObject *parent) : QObject(parent), m_bus(new SlcanBus(this))
{
    m_hooks.find = [](const CanAdapterRef &previous) { return SlcanBus::matchAdapter(previous, SlcanBus::adapters()); };
    m_hooks.openBus = [](SlcanBus &bus, const QString &port) { return bus.open(port); };
    m_reconnectTimer.setSingleShot(true);
    connect(&m_reconnectTimer, &QTimer::timeout, this, &CanSession::reconnectNow);
    m_tick.setInterval(TickMs);
    m_tick.setTimerType(Qt::PreciseTimer);
    connect(&m_tick, &QTimer::timeout, this, &CanSession::tick);
    m_sdoTimer.setSingleShot(true);
    m_sdoTimer.setTimerType(Qt::PreciseTimer);
    connect(&m_sdoTimer, &QTimer::timeout, this, &CanSession::sdoTimeout);
    m_armTimer.setInterval(ArmKeepAliveMs);
    m_armTimer.setTimerType(Qt::PreciseTimer);
    connect(&m_armTimer, &QTimer::timeout, this, &CanSession::armKeepAlive);
    connect(m_bus, &SlcanBus::opened, this, [this] {
        if (m_opening && !m_closing) startIdentification();
    });
    connect(m_bus, &SlcanBus::closed, this, [this] {
        if (!m_closing && (m_open || m_opening)) fail(QStringLiteral("CAN 适配器已关闭。"), true);
    });
    connect(m_bus, &SlcanBus::frameReceived, this, &CanSession::receiveFrame);
    connect(m_bus, &SlcanBus::failed, this, [this](const QString &message) {
        if (!m_closing && (m_open || m_opening)) fail(message, true);
    });
    connect(m_bus, &SlcanBus::logMessage, this, &CanSession::logMessage);
}

CanSession::~CanSession()
{
    // Still disables a drive this session enabled, without notifying half-destroyed receivers.
    const QSignalBlocker blocker(this);
    disconnectPort();
}

bool CanSession::selectNode(int node)
{
    if (node < 1 || node > 127) {
        emit linkError(QStringLiteral("CAN 节点地址须为 1 至 127。"));
        return false;
    }
    m_node = quint8(node);
    m_timeouts = 0;
    m_badFrames = 0;
    emitCounters();
    return true;
}

bool CanSession::open(const QString &port, int node)
{
    disconnectPort();
    if (!selectNode(node)) return false;
    const auto adapter = m_hooks.find({port, {}});
    m_adapter = {port, adapter.port == port ? adapter.serial : QString()};
    m_autoReconnect = true;
    m_guardAdoption = false;
    m_lastUid.clear();
    return openBus(port);
}

bool CanSession::openBus(const QString &port)
{
    m_send = [this](const CanFrame &frame) { return m_bus->send(frame); };
    m_close = [this] { m_bus->close(); };
    m_opening = true;
    emit busyChanged(true);
    if (!m_hooks.openBus(*m_bus, port)) {
        if (m_opening) fail(QStringLiteral("CAN 适配器打开失败。"), true);
        return false;
    }
    return m_opening || m_open;
}

void CanSession::setReconnectHooks(ReconnectHooks hooks)
{
    if (!hooks.find) hooks.find = [](const CanAdapterRef &previous) { return SlcanBus::matchAdapter(previous, SlcanBus::adapters()); };
    if (!hooks.openBus) hooks.openBus = [](SlcanBus &bus, const QString &port) { return bus.open(port); };
    m_hooks = std::move(hooks);
}

// Reopens the adapter after a link failure. It only identifies the node again:
// no NMT command beyond the normal start, no control word, no fault reset.
void CanSession::reconnectNow()
{
    if (!m_autoReconnect || m_open || m_opening) return;
    const auto adapter = m_hooks.find(m_adapter);
    if (adapter.port.isEmpty()) {
        fail(QStringLiteral("未找到 CAN 适配器。"), true);
        return;
    }
    m_adapter = adapter;
    m_guardAdoption = true;
    emit logMessage(QStringLiteral("重新打开 CAN 适配器 %1。").arg(adapter.port));
    openBus(adapter.port);
}

void CanSession::endReconnect()
{
    const bool active = m_reconnectAttempt > 0;
    m_reconnectTimer.stop();
    m_reconnectAttempt = 0;
    if (active) emit reconnecting(0, m_hooks.attempts);
}

void CanSession::attachTransport(std::function<bool(const CanFrame &)> send, std::function<void()> close, int node)
{
    disconnectPort();
    if (!selectNode(node)) return;
    m_send = std::move(send);
    m_close = std::move(close);
    if (!m_send) {
        emit linkError(QStringLiteral("CAN 传输接口不可用。"));
        return;
    }
    startIdentification();
}

bool CanSession::busy() const
{
    return m_opening || (m_open && !m_ready) || m_commandActive || m_readbacks > 0;
}

bool CanSession::fresh() const
{
    if (!m_ready || m_lastTpdo1 < 0 || m_lastTelemetry < 0) return false;
    const auto t = now();
    return t - m_lastTpdo1 < PdoFreshMs && t - m_lastTelemetry < TelemetryFreshMs;
}

void CanSession::startIdentification()
{
    m_opening = false;
    m_open = true;
    m_clock.start();
    m_openedAt = 0;
    m_tick.start();
    emit opened(true);
    emit busyChanged(true);
    emit logMessage(QStringLiteral("正在读取 CAN 节点 %1 的设备信息（CANopen）。").arg(m_node));
    const auto refused = [this](quint16 index, quint8 sub, quint32 abort) {
        fail(QStringLiteral("CAN 节点 %1 拒绝读取 %2（%3）。").arg(m_node).arg(sdoObject(index, sub), abortText(abort)));
    };
    read(0x1018, 2, 4, Priority::Control, 0, [this, refused](const SdoResult &product) {
        if (!product.ok) { refused(0x1018, 2, product.abort); return; }
        if (product.value != ProductCode) {
            fail(QStringLiteral("CAN 节点 %1 的产品码 0x%2 不是本关节。").arg(m_node).arg(product.value, 8, 16, QLatin1Char('0')));
            return;
        }
        read(0x1018, 3, 4, Priority::Control, 0, [this, refused](const SdoResult &version) {
            if (!version.ok) { refused(0x1018, 3, version.abort); return; }
            if (version.value < MinimumVersion) {
                fail(QStringLiteral("CAN 节点固件版本过旧（%1.%2），需要 3.0 或更新的 CANopen 固件，请升级固件。")
                         .arg(version.value >> 16).arg(version.value & 0xffff));
                return;
            }
            read(0x1017, 0, 2, Priority::Control, 0, [this, refused](const SdoResult &heartbeat) {
                if (!heartbeat.ok) { refused(0x1017, 0, heartbeat.abort); return; }
                m_heartbeatMs = heartbeat.value ? qBound(100, int(heartbeat.value), 5000) : 1000;
                identified();
            }, true);
        }, true);
    }, true);
}

void CanSession::identified()
{
    sendNmt(Nmt::Start);
    if (!m_open) return;
    m_started = true;
    m_lastNmtStart = now();
    emit logMessage(QStringLiteral("CAN 节点 %1 已识别，已发送 NMT 启动；心跳周期 %2 ms。").arg(m_node).arg(m_heartbeatMs));
    query("INFO", Priority::Control);
}

void CanSession::fail(const QString &message, bool recoverable)
{
    if (m_closing) return;
    const bool retry = recoverable && m_autoReconnect && (m_ready || m_reconnectAttempt > 0) &&
        m_reconnectAttempt < m_hooks.attempts;
    emit logMessage(message);
    // The first failure tells the UI to drop pending work; the retries stay quiet until the last one.
    if (!retry || m_reconnectAttempt == 0) emit linkError(message);
    if (m_commandActive) {
        const auto text = m_commandText;
        m_commandActive = false;
        emit commandFinished(QString::fromLatin1(text), false, QStringLiteral("未确认执行结果；通信已停止"));
    }
    teardown();
    if (retry) {
        ++m_reconnectAttempt;
        emit logMessage(QStringLiteral("CAN 链路中断，%1 ms 后重连（%2/%3）。")
                            .arg(m_hooks.delayMs).arg(m_reconnectAttempt).arg(m_hooks.attempts));
        emit reconnecting(m_reconnectAttempt, m_hooks.attempts);
        m_reconnectTimer.start(m_hooks.delayMs);
    } else {
        m_autoReconnect = false;
        m_guardAdoption = false;
        endReconnect();
    }
}

void CanSession::disconnectPort()
{
    if (m_closing) return;
    m_autoReconnect = false;
    m_guardAdoption = false;
    endReconnect();
    teardown();
}

void CanSession::teardown()
{
    if (m_closing) return;
    const bool wasOpen = m_open || m_opening;
    m_closing = true;
    if (m_open && m_send && (m_controlled || m_keepAlive || m_stopping)) {
        // Only the session that enabled the drive disables it on close; a read-only session sends nothing.
        CanFrame pdo;
        pdo.id = Cob::Rpdo2 + m_node;
        pdo.data = QByteArray(6, '\0');
        m_send(pdo);
        CanFrame request;
        request.id = Cob::SdoRequest + m_node;
        request.data = sdo(0x2B, 0x6040, 0, Control::DisableVoltage);
        m_send(request);
    }
    m_tick.stop();
    m_sdoTimer.stop();
    m_armTimer.stop();
    m_armActive = m_armStopPending = m_armStopFailed = false;
    m_queue.clear();
    m_job = {};
    m_phase = SdoPhase::Idle;
    m_wait.reset();
    ++m_flow;
    m_open = m_opening = m_started = false;
    m_commandActive = false;
    m_commandText.clear();
    m_commandVerb.clear();
    m_readbacks = 0;
    m_keepAlive = m_controlled = m_halt = m_stopping = m_fallback = m_stopReading = false;
    m_restartAt = -1;
    m_controlword = Control::DisableVoltage;
    m_haveInfo = m_haveParameters = m_haveStatus = m_haveTpdo2 = m_haveTpdo3 = false;
    m_holdEmit = m_pdoSinceEmit = false;
    m_telemetry.clear();
    m_parameters.clear();
    m_lastTelemetry = m_lastEmit = -1;
    m_canCounters.clear();
    m_lastHeartbeat = m_lastPdo = m_lastTpdo1 = m_lastNmtStart = -1;
    m_heartbeatMs = 1000;
    m_gear = 0;
    m_statusword = 0;
    m_statusCount = 0;
    setReady(false);
    const auto close = std::move(m_close);
    m_close = {};
    m_send = {};
    if (close) close();
    m_closing = false;
    emit busyChanged(false);
    if (wasOpen) emit opened(false);
}

void CanSession::setReady(bool ready)
{
    if (m_ready == ready) return;
    m_ready = ready;
    if (ready) endReconnect();
    emit readyChanged(ready);
}

void CanSession::countBadFrame()
{
    ++m_badFrames;
    emitCounters();
}

void CanSession::emitCounters()
{
    emit countersChanged(m_timeouts, m_badFrames);
}

bool CanSession::transmit(quint32 id, const QByteArray &data)
{
    if (!m_send) return false;
    CanFrame frame;
    frame.id = id;
    frame.data = data;
    if (m_send(frame)) return true;
    if (m_open || m_opening) fail(QStringLiteral("CAN 报文发送失败，请检查适配器。"), true);
    return false;
}

void CanSession::sendNmt(quint8 command)
{
    QByteArray data(2, '\0');
    data[0] = char(command);
    data[1] = char(m_node); // addressed to this node only, never broadcast
    transmit(Cob::Nmt, data);
}

void CanSession::tick()
{
    if (!m_open) return;
    const auto t = now();
    if (m_restartAt >= 0 && t >= m_restartAt) {
        m_restartAt = -1;
        m_lastNmtStart = t;
        sendNmt(Nmt::Start);
        if (!m_open) return;
        emit logMessage(QStringLiteral("已发送 NMT 启动，恢复 PDO。"));
    }
    if (m_keepAlive) sendControlPdo();
    else if (m_stopping) sendDisablePdo(Control::DisableVoltage);
    if (!m_open) return;
    if (m_stopping && !m_stopReading && m_restartAt < 0 && t - m_lastTpdo1 > 100) {
        // Without TPDO1 the statusword is polled by SDO.
        m_stopReading = true;
        read(0x6041, 0, 2, Priority::Stop, m_flow, [this](const SdoResult &result) {
            m_stopReading = false;
            if (result.ok) receiveStatus(quint16(result.value), std::nullopt);
        });
        if (!m_open) return;
    }
    checkStop();
    if (!m_open) return;
    checkWait();
    if (!m_open) return;
    watchdog();
    if (!m_open) return;
    // The gap counts from the last TELEM so a long segmented transfer leaves the SDO channel
    // free for commands. During RESET the node may restart: no transfer starts into that window.
    if (m_ready && !m_readbacks && m_commandVerb != "RESET" && !queued("TELEM") && t - m_lastTelemetry >= TelemetryPeriodMs)
        query("TELEM", Priority::Poll);
    if (m_open && m_ready && !m_holdEmit && m_pdoSinceEmit && t - m_lastEmit >= EmitPeriodMs) emitTelemetry();
}

void CanSession::watchdog()
{
    const auto t = now();
    const qint64 limit = 3LL * m_heartbeatMs;
    const qint64 alive = qMax(qMax(m_lastHeartbeat, m_lastPdo), m_openedAt);
    if (t - alive > limit) {
        fail(QStringLiteral("CAN 节点 %1 掉线：%2 ms 内没有收到心跳或 PDO，请检查接线和供电。").arg(m_node).arg(t - alive), true);
        return;
    }
    if (m_ready && t - qMax(m_lastTpdo1, m_lastNmtStart) > limit)
        fail(QStringLiteral("CAN 节点 %1 的实时数据（TPDO1）已中断 %2 ms。").arg(m_node).arg(t - qMax(m_lastTpdo1, m_lastNmtStart)), true);
}

// ---- SDO client -------------------------------------------------------------

void CanSession::read(quint16 index, quint8 sub, int size, Priority priority, int flow, SdoDone done, bool requeue)
{
    SdoJob job;
    job.kind = SdoKind::Read;
    job.priority = priority;
    job.index = index;
    job.sub = sub;
    job.size = size;
    job.flow = flow;
    job.done = std::move(done);
    job.requeue = requeue;
    submit(std::move(job));
}

void CanSession::write(quint16 index, quint8 sub, int size, quint32 value, Priority priority, int flow, SdoDone done)
{
    SdoJob job;
    job.kind = SdoKind::Write;
    job.priority = priority;
    job.index = index;
    job.sub = sub;
    job.size = size;
    job.value = size == 4 ? value : value & ((1U << (8 * size)) - 1U);
    job.flow = flow;
    job.done = std::move(done);
    submit(std::move(job));
}

void CanSession::exchange(const QByteArray &text, Priority priority, int flow, bool requeue, SdoDone done)
{
    SdoJob job;
    job.kind = SdoKind::Exchange;
    job.priority = priority;
    job.index = 0x2020;
    job.text = text;
    job.value = ++m_sequence;
    job.payload = JointProtocol::encode(m_node, 1, quint16(job.value), text);
    job.flow = flow;
    job.requeue = requeue;
    job.done = std::move(done);
    submit(std::move(job));
}

void CanSession::query(const QByteArray &text, Priority priority, bool readback)
{
    exchange(text, priority, 0, true, [this, text, readback](const SdoResult &result) {
        if (!result.ok) {
            fail(QStringLiteral("设备读取 %1 失败（%2），请检查固件是否匹配。").arg(QString::fromLatin1(text), abortText(result.abort)));
            return;
        }
        const QByteArray prefix = text + ' ';
        for (auto line : result.data.split('\n')) {
            line = line.trimmed();
            if (line.startsWith(prefix)) {
                receiveQuery(text, line, readback);
                return;
            }
        }
        fail(QStringLiteral("设备读取失败，请检查固件是否匹配。"));
    });
}

void CanSession::submit(SdoJob job)
{
    qsizetype at = 0;
    while (at < m_queue.size() && int(m_queue.at(at).priority) <= int(job.priority)) ++at;
    m_queue.insert(at, std::move(job));
    pumpSdo();
}

void CanSession::pumpSdo()
{
    while (m_open && m_phase == SdoPhase::Idle && !m_queue.isEmpty()) {
        m_job = m_queue.takeFirst();
        if (m_job.flow && m_job.flow != m_flow) {
            m_job = {};
            continue;
        }
        if (m_job.kind == SdoKind::Exchange && m_job.payload.isEmpty()) {
            SdoResult result;
            result.abort = Abort::Length;
            finishJob(result);
            return;
        }
        m_attempt = 0;
        beginJob();
    }
}

void CanSession::beginJob()
{
    switch (m_job.kind) {
    case SdoKind::Read:
        m_phase = SdoPhase::Expedited;
        sendSdo(sdo(0x40, m_job.index, m_job.sub));
        break;
    case SdoKind::Write:
        m_phase = SdoPhase::Expedited;
        sendSdo(sdo(quint8(0x23 | ((4 - m_job.size) << 2)), m_job.index, m_job.sub, m_job.value));
        break;
    case SdoKind::Exchange:
        m_phase = SdoPhase::DownloadInit;
        m_replyDeadline = now() + ReplyWaitMs;
        sendSdo(sdo(0x21, 0x2020, 0, quint32(m_job.payload.size())));
        break;
    }
}

void CanSession::sendSdo(const QByteArray &data)
{
    m_request = data;
    m_sdoTimer.start(SdoResponseMs);
    transmit(Cob::SdoRequest + m_node, data);
}

void CanSession::delaySdo(const QByteArray &data, SdoPhase phase)
{
    m_delayed = data;
    m_resume = phase;
    m_phase = SdoPhase::Delay;
    m_sdoTimer.start(SdoBusyPollMs);
}

void CanSession::sdoTimeout()
{
    if (!m_open || m_phase == SdoPhase::Idle) return;
    if (m_phase == SdoPhase::Delay) {
        m_phase = m_resume;
        sendSdo(m_delayed);
        return;
    }
    ++m_timeouts;
    emitCounters();
    const auto object = sdoObject(m_job.index, m_job.sub);
    if (m_attempt >= SdoRetries) {
        fail(QStringLiteral("CAN 节点 %1 未回应 SDO %2（已重试 %3 次），请检查接线、终端电阻、节点地址及设备供电。")
                 .arg(m_node).arg(object).arg(SdoRetries), true);
        return;
    }
    // The first loss may be the adapter's CAN side stuck: restart its channel before the retry.
    if (m_attempt == 0) m_bus->resetChannel();
    ++m_attempt;
    emit logMessage(QStringLiteral("SDO %1 应答超时，第 %2 次重试。").arg(object).arg(m_attempt));
    // The node answers a repeated segment request again without executing it twice.
    sendSdo(m_request);
}

void CanSession::retryExchange(const QString &reason)
{
    countBadFrame();
    if (m_attempt >= SdoRetries) {
        transmit(Cob::SdoRequest + m_node, sdo(0x80, 0x2020, 0, Abort::Command));
        if (m_open) fail(QStringLiteral("CAN 0x2020 传输错误：%1（已重试 %2 次）。").arg(reason).arg(SdoRetries), true);
        return;
    }
    ++m_attempt;
    emit logMessage(QStringLiteral("CAN 0x2020 传输错误：%1，第 %2 次重试。").arg(reason).arg(m_attempt));
    // The reply stays stored on the node: a new upload initiate reads it again from the start.
    m_phase = SdoPhase::UploadInit;
    sendSdo(sdo(0x40, 0x2020, 0));
}

void CanSession::restartSdo()
{
    if (m_phase == SdoPhase::Idle) return;
    m_sdoTimer.stop();
    m_attempt = 0;
    if (m_job.flow && m_job.flow != m_flow) {
        // The command that issued it has already been reported as not completed.
        m_job = {};
        m_phase = SdoPhase::Idle;
        pumpSdo();
        return;
    }
    beginJob();
}

void CanSession::receiveSdo(const QByteArray &data)
{
    if (data.size() != 8) {
        countBadFrame();
        return;
    }
    if (m_phase == SdoPhase::Idle || m_phase == SdoPhase::Delay) return; // late reply of a finished transfer
    const quint8 command = byteAt(data, 0);
    const bool same = le16(data, 1) == m_job.index && byteAt(data, 3) == m_job.sub;
    const quint32 value = le32(data, 4);
    if (command == 0x80) {
        if (!same) return;
        if (m_job.kind == SdoKind::Exchange && value == Abort::State && now() < m_replyDeadline
            && (m_phase == SdoPhase::DownloadInit || m_phase == SdoPhase::UploadInit)) {
            // The console is still executing a request; poll until its reply is ready.
            delaySdo(m_request, m_phase);
            return;
        }
        SdoResult result;
        result.abort = value;
        finishJob(result);
        return;
    }
    switch (m_phase) {
    case SdoPhase::Expedited: {
        if (!same) return;
        SdoResult result;
        result.ok = true;
        if (m_job.kind == SdoKind::Write) {
            if (command == 0x60) finishJob(result);
            return;
        }
        if ((command & 0xE2) != 0x42) return;
        const int size = (command & 1) ? 4 - ((command >> 2) & 3) : 4;
        if (m_job.size && size != m_job.size) {
            countBadFrame();
            return;
        }
        result.value = size == 4 ? value : value & ((1U << (8 * size)) - 1U);
        finishJob(result);
        return;
    }
    case SdoPhase::DownloadInit:
        if (!same || command != 0x60) return;
        m_offset = 0;
        m_toggle = 0;
        downloadSegment();
        return;
    case SdoPhase::DownloadSegment:
        if (command != (0x20 | m_toggle)) return;
        m_offset += m_segment;
        m_toggle ^= 0x10;
        if (m_offset < m_job.payload.size()) {
            downloadSegment();
            return;
        }
        m_phase = SdoPhase::UploadInit;
        sendSdo(sdo(0x40, 0x2020, 0));
        return;
    case SdoPhase::UploadInit:
        if (!same || (command & 0xE0) != 0x40) return;
        if (command != 0x41 || value < 11 || value > quint32(JointProtocol::MaxPayload + 10)) {
            retryExchange(QStringLiteral("应答长度无效"));
            return;
        }
        m_expected = value;
        m_upload.clear();
        m_toggle = 0;
        m_phase = SdoPhase::UploadSegment;
        sendSdo(sdo(0x60));
        return;
    case SdoPhase::UploadSegment: {
        if ((command & 0xE0) != 0 || (command & 0x10) != m_toggle) return;
        const int count = 7 - ((command >> 1) & 7);
        const bool last = command & 1;
        if ((!last && count != 7) || m_upload.size() + count > m_expected || (last && m_upload.size() + count != m_expected)) {
            retryExchange(QStringLiteral("上传分段长度错误"));
            return;
        }
        m_upload += data.mid(1, count);
        if (!last) {
            m_toggle ^= 0x10;
            sendSdo(sdo(quint8(0x60 | m_toggle)));
            return;
        }
        SdoResult result;
        if (!decodeReply(m_upload, quint16(m_job.value), &result.data)) {
            retryExchange(QStringLiteral("应答帧校验失败"));
            return;
        }
        result.ok = true;
        finishJob(result);
        return;
    }
    case SdoPhase::Idle:
    case SdoPhase::Delay:
        return;
    }
}

void CanSession::downloadSegment()
{
    m_segment = int(qMin<qsizetype>(7, m_job.payload.size() - m_offset));
    const bool last = m_offset + m_segment == m_job.payload.size();
    QByteArray frame(8, '\0');
    frame[0] = char(m_toggle | ((7 - m_segment) << 1) | (last ? 1 : 0));
    for (int i = 0; i < m_segment; ++i) frame[1 + i] = m_job.payload.at(m_offset + i);
    m_phase = SdoPhase::DownloadSegment;
    sendSdo(frame);
}

bool CanSession::decodeReply(const QByteArray &bytes, quint16 sequence, QByteArray *payload)
{
    JointProtocol::Decoder decoder;
    const auto frames = decoder.feed(bytes);
    if (frames.size() != 1 || decoder.errors() || frames.first().payload.size() + 10 != bytes.size()) return false;
    const auto &frame = frames.first();
    if (frame.type != 2 || frame.node != m_node || frame.sequence != sequence) return false;
    *payload = frame.payload;
    return true;
}

void CanSession::finishJob(const SdoResult &result)
{
    m_sdoTimer.stop();
    m_phase = SdoPhase::Idle;
    SdoJob job = std::move(m_job);
    m_job = {};
    if (job.done && (!job.flow || job.flow == m_flow)) job.done(result);
    if (m_open) pumpSdo();
}

void CanSession::preemptSdo()
{
    for (auto i = m_queue.begin(); i != m_queue.end();)
        i = (i->flow && i->flow != m_flow) ? m_queue.erase(i) : i + 1;
    if (m_phase == SdoPhase::Idle) return;
    const bool transfer = m_job.kind == SdoKind::Exchange && m_phase != SdoPhase::DownloadInit
        && !(m_phase == SdoPhase::Delay && m_resume == SdoPhase::DownloadInit);
    m_sdoTimer.stop();
    m_phase = SdoPhase::Idle;
    SdoJob job = std::move(m_job);
    m_job = {};
    if (transfer && !transmit(Cob::SdoRequest + m_node, sdo(0x80, 0x2020, 0, Abort::General))) return;
    if (!job.requeue || (job.flow && job.flow != m_flow)) return;
    qsizetype at = 0;
    while (at < m_queue.size() && int(m_queue.at(at).priority) < int(job.priority)) ++at;
    m_queue.insert(at, std::move(job));
}

bool CanSession::queued(const QByteArray &text) const
{
    if (m_phase != SdoPhase::Idle && m_job.kind == SdoKind::Exchange && m_job.text == text) return true;
    for (const auto &job : m_queue)
        if (job.kind == SdoKind::Exchange && job.text == text) return true;
    return false;
}

bool CanSession::readPending(quint16 index) const
{
    if (m_phase != SdoPhase::Idle && m_job.kind == SdoKind::Read && m_job.index == index) return true;
    for (const auto &job : m_queue)
        if (job.kind == SdoKind::Read && job.index == index) return true;
    return false;
}

// ---- Device data ------------------------------------------------------------

void CanSession::receiveFrame(const CanFrame &frame)
{
    if (!m_open || frame.extended) return;
    const auto &data = frame.data;
    const auto t = now();
    const quint32 id = frame.id;
    if (id == Cob::SdoResponse + m_node) {
        receiveSdo(data);
    } else if (id == Cob::Heartbeat + m_node) {
        if (data.size() != 1) { countBadFrame(); return; }
        m_lastHeartbeat = t;
        const quint8 state = byteAt(data, 0);
        if (!m_started) {
            // A node left in NMT Stopped does not answer SDO. Pre-operational lets the
            // identification through and starts no PDO; the drive is already off.
            if (state == Nmt::Stopped && (m_lastNmtStart < 0 || t - m_lastNmtStart >= 1000)) {
                m_lastNmtStart = t;
                emit logMessage(QStringLiteral("CAN 节点 %1 处于 NMT 停止状态，发送 NMT 预运行后再读取。").arg(m_node));
                sendNmt(Nmt::PreOperational);
            }
            return;
        }
        if (state == Nmt::BootUp) {
            emit logMessage(QStringLiteral("CAN 节点 %1 已重启。").arg(m_node));
            if (m_keepAlive || m_controlled) releaseControl(QStringLiteral("设备重启，控制已释放。"));
            setArmActive(false);
            if (m_commandActive && m_commandVerb != "STOP" && m_commandVerb != "RESET")
                finishCommand(false, "设备已重启，操作未完成");
            if (!m_open) return;
            m_lastNmtStart = t;
            sendNmt(Nmt::Start);
            // The rebooted node lost any transfer in progress.
            if (m_open) restartSdo();
        } else if (state != Nmt::Operational && !m_fallback && m_restartAt < 0 && t - m_lastNmtStart >= 1000) {
            emit logMessage(QStringLiteral("CAN 节点 %1 不在运行状态（NMT %2），重新发送 NMT 启动。").arg(m_node).arg(state));
            m_lastNmtStart = t;
            sendNmt(Nmt::Start);
        }
    } else if (id == Cob::Tpdo1 + m_node) {
        if (data.size() != 7) { countBadFrame(); return; }
        m_lastTpdo1 = m_lastPdo = t;
        m_pdoSinceEmit = true;
        m_actualPosition = qint32(le32(data, 3));
        receiveStatus(le16(data, 0), qint8(byteAt(data, 2)));
    } else if (id == Cob::Tpdo2 + m_node) {
        if (data.size() != 8) { countBadFrame(); return; }
        m_lastPdo = t;
        m_haveTpdo2 = m_pdoSinceEmit = true;
        m_velocity = qint32(le32(data, 0));
        m_current = qint16(le16(data, 4));
        m_busVoltage = le16(data, 6);
    } else if (id == Cob::Tpdo3 + m_node) {
        if (data.size() != 8) { countBadFrame(); return; }
        m_lastPdo = t;
        m_haveTpdo3 = m_pdoSinceEmit = true;
        m_errorCode = le16(data, 0);
        m_faults = le32(data, 2);
        m_mosTemperature = qint16(le16(data, 6));
    } else if (id == Cob::Emergency + m_node) {
        if (data.size() != 8) { countBadFrame(); return; }
        const quint16 code = le16(data, 0);
        emit logMessage(code ? QStringLiteral("设备紧急报文  错误码 0x%1 · %2").arg(code, 4, 16, QLatin1Char('0'))
                                   .arg(JointProtocol::faultText(le32(data, 3)))
                             : QStringLiteral("设备紧急报文  故障已清除"));
    }
}

void CanSession::receiveStatus(quint16 statusword, std::optional<qint8> mode)
{
    const bool had = m_haveStatus;
    const auto before = state();
    const bool wasCalibrating = m_statusword & Status::Calibrating;
    m_statusword = statusword;
    if (mode) m_modeDisplay = *mode;
    m_haveStatus = true;
    ++m_statusCount;
    const auto after = state();
    const bool calibrating = statusword & Status::Calibrating;
    if (!had || before != after || wasCalibrating != calibrating)
        emit logMessage(QStringLiteral("驱动状态  %1%2").arg(stateName(after), calibrating ? QStringLiteral(" · 校准中") : QString()));
    if (m_keepAlive && !m_commandActive && after != DriveState::OperationEnabled)
        releaseControl(QStringLiteral("驱动已离开 Operation Enabled（%1），停止发送 RPDO。").arg(stateName(after)));
    if (m_controlled && !m_keepAlive && !m_commandActive && !m_stopping && disabledState(after)) m_controlled = false;
    checkStop();
    if (m_open) checkWait();
}

void CanSession::receiveQuery(const QByteArray &text, const QByteArray &line, bool readback)
{
    const auto fields = JointProtocol::parseFields(line);
    if (text == "INFO") {
        if (!JointProtocol::validInfo(fields)) { fail(QStringLiteral("设备协议不兼容，请使用匹配的固件。")); return; }
        const auto uid = fields.value(QStringLiteral("UID"));
        if (m_reconnectAttempt > 0 && !m_lastUid.isEmpty() && !uid.isEmpty() && uid != m_lastUid) {
            // Another joint answers on this node address: never carry on as if nothing happened.
            fail(QStringLiteral("重连后的设备不是掉线前的关节（UID %1，原 %2），已停止重连。").arg(uid, m_lastUid));
            return;
        }
        if (!uid.isEmpty()) m_lastUid = uid;
        emit logMessage(QStringLiteral("接收  %1").arg(QString::fromLatin1(line)));
        const bool first = !m_haveInfo;
        m_haveInfo = true;
        emit infoReceived(fields);
        if (first && m_open) query("PARAMS", Priority::Control);
    } else if (text == "PARAMS") {
        if (!JointProtocol::validParameters(fields)) { fail(QStringLiteral("参数字段缺失或超出允许范围。")); return; }
        emit logMessage(QStringLiteral("接收  %1").arg(QString::fromLatin1(line)));
        const bool first = !m_haveParameters;
        m_haveParameters = true;
        m_parameters = fields;
        if (readback && m_readbacks > 0) --m_readbacks;
        if (first) query("TELEM", Priority::Control);
        emit parametersReceived(fields);
        if (m_open) emit busyChanged(busy());
    } else {
        if (!JointProtocol::validTelemetry(fields)) { fail(QStringLiteral("遥测字段缺失或数值无效。")); return; }
        m_telemetry = fields;
        logCanCounters(fields);
        m_gear = fields.value(QStringLiteral("GEAR")).toInt();
        m_lastTelemetry = now();
        // After an automatic reconnect nobody asked for the motion that is still running: stop it, never adopt it.
        bool stopRunning = false;
        if (!m_ready && m_guardAdoption) {
            m_guardAdoption = false;
            stopRunning = JointProtocol::localMotionActive(fields) || fields.value(QStringLiteral("EN")) == QLatin1String("1") ||
                (m_haveStatus && state() == DriveState::OperationEnabled);
        }
        setArmActive(stopRunning ? false : JointProtocol::localMotionActive(fields));
        if (readback) m_holdEmit = false;
        if (!m_ready) {
            m_msBase = fields.value(QStringLiteral("MS")).toUInt();
            m_msClock = now();
            setReady(true);
            emit logMessage(QStringLiteral("CAN 节点 %1 已连接（CiA 402）。").arg(m_node));
            emit busyChanged(busy());
        }
        if (stopRunning && m_open) {
            emit logMessage(QStringLiteral("自动重连后设备仍在运动，已发送停止。"));
            // Always with the text STOP as well: the motion may be local (arm, IFSPEED) whatever EN/ST say.
            if (m_commandActive) emergencyStop();
            else { beginCommand("STOP", "STOP"); startStop(true); }
        }
        if (m_open && !m_holdEmit) emitTelemetry();
    }
}

// The firmware's CAN error counters (TELEM CANTEC/CANREC/CANBO/CANLOST): one log line per change.
void CanSession::logCanCounters(const JointProtocol::Fields &fields)
{
    if (!fields.contains(QStringLiteral("CANBO"))) return; // older firmware
    const auto value = [&fields](const char *key) { return fields.value(QString::fromLatin1(key)).toULongLong(); };
    const QString text = QStringLiteral("TEC=%1 REC=%2 总线关闭=%3 丢帧=%4")
        .arg(value("CANTEC")).arg(value("CANREC")).arg(value("CANBO")).arg(value("CANLOST"));
    if (text == m_canCounters) return;
    const bool first = m_canCounters.isEmpty();
    m_canCounters = text;
    if (first && value("CANBO") == 0 && value("CANLOST") == 0) return; // a clean baseline
    emit logMessage(QStringLiteral("固件 CAN 计数  %1").arg(text));
}

JointProtocol::Fields CanSession::mergedTelemetry() const
{
    auto fields = m_telemetry;
    // Device time continues from the last TELEM sample at host rate, keeping plots monotonic.
    fields.insert(QStringLiteral("MS"), QString::number(quint32(m_msBase + quint32(now() - m_msClock))));
    // This session is the CAN master; CANOWN reports another port's lockout only on RS485.
    fields.insert(QStringLiteral("CANOWN"), QStringLiteral("0"));
    if (m_gear > 0 && m_lastTpdo1 >= 0)
        fields.insert(QStringLiteral("POS"), QString::number(millidegreesToCounts(m_actualPosition, m_gear)));
    if (m_gear > 0 && m_haveTpdo2) {
        fields.insert(QStringLiteral("SPDm"), QString::number(millidegreesPerSecondToMilliRpm(m_velocity, m_gear)));
        fields.insert(QStringLiteral("IQ"), QString::number(m_current));
        fields.insert(QStringLiteral("BUSmV"), QString::number(m_busVoltage));
    }
    if (m_haveTpdo3) {
        fields.insert(QStringLiteral("FLT"), QString::number(m_faults));
        if (m_mosTemperature != std::numeric_limits<qint16>::min()) // INT16_MIN: no valid sensor reading
            fields.insert(QStringLiteral("MOSmC"), QString::number(qint32(m_mosTemperature) * 100));
    }
    return fields;
}

void CanSession::emitTelemetry()
{
    if (!m_ready || m_telemetry.isEmpty()) return;
    m_lastEmit = now();
    m_pdoSinceEmit = false;
    emit telemetryReceived(mergedTelemetry());
}

qint64 CanSession::actualCounts() const
{
    return m_gear > 0 ? millidegreesToCounts(m_actualPosition, m_gear) : 0;
}

void CanSession::requestParameters()
{
    if (!m_open || !m_haveInfo || queued("PARAMS")) return;
    query("PARAMS", Priority::Command);
}

// ---- CiA 402 control ----------------------------------------------------------

void CanSession::sendControlPdo()
{
    const quint16 word = m_controlword | (m_halt ? Control::Halt : 0);
    if (m_mode == Mode::ProfileVelocity) {
        QByteArray data(6, '\0');
        put16(data, 0, word);
        put32(data, 2, quint32(m_targetVelocity));
        transmit(Cob::Rpdo2 + m_node, data);
    } else {
        QByteArray data(7, '\0');
        put16(data, 0, word);
        data[2] = char(m_mode);
        put32(data, 3, quint32(m_targetPosition));
        transmit(Cob::Rpdo1 + m_node, data);
    }
}

void CanSession::sendDisablePdo(quint16 controlword)
{
    // RPDO2 carries no mode or position, so nothing in it can be rejected as out of range.
    QByteArray data(6, '\0');
    put16(data, 0, controlword);
    transmit(Cob::Rpdo2 + m_node, data);
}

void CanSession::waitFor(std::function<bool()> done, int timeoutMs, std::function<void()> onDone,
                         std::function<void(bool)> onFail, std::function<bool()> failed)
{
    Wait wait;
    wait.done = std::move(done);
    wait.failed = std::move(failed);
    wait.onDone = std::move(onDone);
    wait.onFail = std::move(onFail);
    wait.deadline = now() + timeoutMs;
    wait.flow = m_flow;
    m_wait = std::move(wait);
    checkWait();
}

void CanSession::checkWait()
{
    if (!m_wait) return;
    if (m_wait->flow != m_flow) {
        m_wait.reset();
        return;
    }
    if (m_wait->done()) {
        auto next = std::move(m_wait->onDone);
        m_wait.reset();
        next();
        return;
    }
    if (m_wait->failed && m_wait->failed()) {
        auto next = std::move(m_wait->onFail);
        m_wait.reset();
        next(false);
        return;
    }
    if (now() >= m_wait->deadline) {
        auto next = std::move(m_wait->onFail);
        m_wait.reset();
        next(true);
    }
}

void CanSession::beginCommand(const QByteArray &text, const QByteArray &verb)
{
    m_commandActive = true;
    m_commandText = text;
    m_commandVerb = verb;
    ++m_flow;
    m_wait.reset();
    emit logMessage(QStringLiteral("发送  %1").arg(QString::fromLatin1(text)));
    emit busyChanged(true);
}

bool CanSession::requestCommand(const QByteArray &command)
{
    if (!fresh() || busy() || command.isEmpty() || command.size() > JointProtocol::MaxCommand) return false;
    for (const auto c : command)
        if (c < 32 || c > 126) return false;
    const auto words = command.simplified().split(' ');
    const auto verb = words.first().toUpper();
    beginCommand(command, verb);
    if (verb == "STOP") {
        startStop();
        return true;
    }
    QTimer::singleShot(0, this, [this, flow = m_flow, verb, words] {
        if (flow == m_flow && m_commandActive) dispatch(verb, words);
    });
    return true;
}

void CanSession::emergencyStop()
{
    if (!m_open || !m_send) {
        emit logMessage(QStringLiteral("CAN 未连接，无法发送停止请求。"));
        return;
    }
    if (m_commandActive && m_commandVerb == "STOP") {
        sendDisablePdo(Control::DisableVoltage);
        return;
    }
    // An arm motion command still in flight may already run on the node: stop it like a running one.
    const bool armCommand = m_commandActive && armMotionVerb(m_commandVerb);
    if (m_commandActive) {
        const auto text = m_commandText;
        m_commandActive = false;
        emit commandFinished(QString::fromLatin1(text), false, QStringLiteral("操作已被停止请求中止，请读取实际状态"));
        if (!m_open) return;
    }
    beginCommand("STOP", "STOP");
    startStop(armCommand);
}

void CanSession::dispatch(const QByteArray &verb, const QList<QByteArray> &words)
{
    bool ok = words.size() == 2;
    const qint64 value = ok ? words.at(1).toLongLong(&ok) : 0;
    if (verb == "SPEED" || verb == "POSITION" || verb == "MOVE" || verb == "MOTOR") {
        if (!ok) finishCommand(false, "ERR COMMAND; SEND HELP");
        else if (verb == "SPEED") runSpeed(value);
        else if (verb == "MOTOR") runMotor(value);
        else runPosition(value, verb == "MOVE");
    } else if (verb == "HOLD" || verb == "RESET") {
        if (words.size() != 1) finishCommand(false, "ERR COMMAND; SEND HELP");
        else if (verb == "HOLD") runHold();
        else runReset();
    } else if (verb == "START") {
        finishCommand(false, "ERR USE CIA402");
    } else {
        // Queries, parameters and all swing-arm commands (ARM, ARMSWING, ARMCAL, ARMHOLD, ARMBL,
        // ARMLOAD, ARMCFG, ARMLOG, ARMBLLOG, ARMFORGET) go raw through the 0x2020 text channel.
        runText(m_commandText);
    }
}

void CanSession::runSpeed(qint64 rpm)
{
    const qint64 limit = m_telemetry.value(QStringLiteral("RMAX")).toLongLong();
    if (rpm && (std::llabs(rpm) < 10 || std::llabs(rpm) > limit)) {
        finishCommand(false, "ERR SPEED EXCEEDS MOTOR RMAX");
        return;
    }
    const qint64 velocity = rpmToMillidegreesPerSecond(rpm, m_gear);
    if (m_gear <= 0 || !fitsInt32(velocity)) {
        finishCommand(false, "ERR SPEED EXCEEDS MOTOR RMAX");
        return;
    }
    const int flow = m_flow;
    if (state() != DriveState::OperationEnabled && !rpm) {
        // Like RS485 SPEED 0 while stopped: preset only, the drive stays disabled.
        write(0x60FF, 0, 4, 0, Priority::Control, flow, [this](const SdoResult &result) {
            if (!result.ok) finishCommand(false, sdoError(0x60FF, result.abort));
            else finishCommand(true, "OK SPEED PRESET RPM=0; PWM OFF");
        });
        return;
    }
    const QByteArray reply = "OK SPEED RPM=" + QByteArray::number(rpm);
    const auto apply = [this, flow, velocity, reply](bool enabledNow) {
        // RPDO2 also carries 0x60FF: the refresh sends the new speed from here on.
        const qint32 previous = m_targetVelocity;
        m_targetVelocity = qint32(velocity);
        sendControlPdo();
        if (!m_open) return;
        write(0x60FF, 0, 4, quint32(qint32(velocity)), Priority::Control, flow,
              [this, previous, reply, enabledNow](const SdoResult &result) {
            if (!result.ok) {
                const QByteArray error = result.abort == Abort::Range ? QByteArray("ERR SPEED EXCEEDS MOTOR RMAX")
                                                                      : sdoError(0x60FF, result.abort);
                if (enabledNow) {
                    enableFailed(error);
                    return;
                }
                m_targetVelocity = previous;
                sendControlPdo();
                if (m_open) finishCommand(false, error);
                return;
            }
            finishCommand(true, reply);
        });
    };
    if (state() == DriveState::OperationEnabled) ensureMode(Mode::ProfileVelocity, [apply] { apply(false); });
    else enable(Mode::ProfileVelocity, [apply] { apply(true); });
}

void CanSession::runPosition(qint64 value, bool relative)
{
    const qint64 current = actualCounts();
    const qint64 counts = relative ? current + value : value;
    const qint64 target = relative ? qint64(m_actualPosition) + countsToMillidegrees(value, m_gear)
                                   : countsToMillidegrees(value, m_gear);
    if (relative && (std::llabs(current) > PositionLimit || m_actualPosition == std::numeric_limits<qint32>::max()
                     || m_actualPosition == std::numeric_limits<qint32>::min())) {
        finishCommand(false, "ERR POSITION OUT OF RANGE; STOP AND ZEROPOS");
        return;
    }
    bool outside = m_gear <= 0 || std::llabs(value) > PositionLimit || std::llabs(counts) > PositionLimit || !fitsInt32(target);
    if (m_telemetry.value(QStringLiteral("PLIM")) == QStringLiteral("1"))
        outside = outside || counts < m_parameters.value(QStringLiteral("PMIN")).toLongLong()
                  || counts > m_parameters.value(QStringLiteral("PMAX")).toLongLong();
    if (outside) {
        finishCommand(false, "ERR POSITION LIMIT");
        return;
    }
    const qint64 reported = relative ? millidegreesToCounts(target, m_gear) : value;
    if (state() == DriveState::OperationEnabled)
        ensureMode(Mode::ProfilePosition, [this, target, reported] { setpoint(qint32(target), reported, false); });
    else
        enable(Mode::ProfilePosition, [this, target, reported] { setpoint(qint32(target), reported, true); });
}

void CanSession::runHold()
{
    const auto done = [this] { finishCommand(true, "OK POSITION COUNTS=" + QByteArray::number(actualCounts())); };
    if (state() != DriveState::OperationEnabled) {
        // Entering Operation Enabled in PP holds the current position.
        enable(Mode::ProfilePosition, done);
        return;
    }
    ensureMode(Mode::ProfilePosition, [this, done] {
        m_halt = true;
        m_targetPosition = m_actualPosition;
        m_controlword = Control::EnableOperation;
        sendControlPdo();
        if (m_open) done();
    });
}

void CanSession::runReset()
{
    const int flow = m_flow;
    m_keepAlive = false;
    m_halt = false;
    m_controlword = Control::DisableVoltage;
    // Fault Reset is the rising edge of bit 7, sent by SDO only: the node answers it
    // before it restarts (FLT != 0), so no request is left in flight across the restart.
    write(0x6040, 0, 2, Control::DisableVoltage, Priority::Control, flow, [this, flow](const SdoResult &) {
        write(0x6040, 0, 2, Control::FaultReset, Priority::Control, flow, [this](const SdoResult &result) {
            if (!result.ok) {
                finishCommand(false, "ERR FAULT RESET REQUIRED");
                return;
            }
            const auto updates = m_statusCount;
            waitFor([this, updates] { return m_statusCount > updates && state() == DriveState::SwitchOnDisabled; }, ResetMs,
                    [this] { finishCommand(true, "OK RESETTING"); },
                    [this](bool) { finishCommand(false, "ERR FAULT RESET REQUIRED"); });
        });
    });
}

void CanSession::runMotor(qint64 model)
{
    if (model < 1 || model > 4) {
        finishCommand(false, "ERR MOTOR SELECTION REQUIRED; USE MOTOR 1..4");
        return;
    }
    write(0x2001, 0, 1, quint32(model), Priority::Control, m_flow, [this, model](const SdoResult &result) {
        if (!result.ok) finishCommand(false, result.abort == Abort::State ? QByteArray("ERR MOTOR REQUIRES STOPPED") : sdoError(0x2001, result.abort));
        else finishCommand(true, "OK MOTOR TYPE=" + QByteArray::number(model));
    });
}

void CanSession::runText(const QByteArray &command)
{
    const QByteArray verb = command.simplified().split(' ').first().toUpper();
    // ARMLOG and ARMBLLOG answer with their record line, not with an OK line.
    const QByteArray expected = verb == "ARMLOG" || verb == "ARMBLLOG" ? verb : "OK " + verb;
    const bool armMotion = armMotionVerb(verb);
    exchange(command, Priority::Command, m_flow, false, [this, expected, armMotion](const SdoResult &result) {
        if (!result.ok) {
            finishCommand(false, sdoError(0x2020, result.abort));
            return;
        }
        for (auto line : result.data.split('\n')) {
            line = line.trimmed();
            if (line.startsWith("ERR ")) {
                finishCommand(false, line);
                return;
            }
            if (line.startsWith(expected) && (line.size() == expected.size() || line.at(expected.size()) == ' '
                                              || line.at(expected.size()) == '=')) {
                // Accepted arm motion is kept alive at once, before the readback TELEM reports it.
                if (armMotion && !line.startsWith("OK IFSPEED PRESET")) setArmActive(true);
                finishCommand(true, line);
                return;
            }
        }
        fail(QStringLiteral("设备应答与请求不匹配，已停止通信。"));
    });
}

void CanSession::enable(qint8 mode, std::function<void()> next)
{
    const auto current = state();
    if (current == DriveState::Fault || current == DriveState::FaultReactionActive) {
        finishCommand(false, "ERR FAULT RESET REQUIRED");
        return;
    }
    if (!(m_statusword & Status::ModelConfirmed)) {
        finishCommand(false, "ERR MOTOR SELECTION REQUIRED; USE MOTOR 1..4");
        return;
    }
    if (m_statusword & Status::Calibrating) {
        finishCommand(false, mode == Mode::ProfileVelocity ? "ERR SPEED REQUIRES WAIT OR RUN" : "ERR POSITION REQUIRES WAIT OR RUN");
        return;
    }
    const int flow = m_flow;
    m_mode = mode;
    m_targetPosition = m_actualPosition;
    m_targetVelocity = 0;
    m_halt = false;
    write(0x6060, 0, 1, quint8(mode), Priority::Control, flow, [this, flow, next](const SdoResult &result) {
        if (!result.ok) {
            finishCommand(false, sdoError(0x6060, result.abort));
            return;
        }
        m_controlled = true;
        m_keepAlive = true;
        enableStep(flow, state(), next);
    });
}

void CanSession::enableStep(int flow, DriveState expected, std::function<void()> next)
{
    const auto current = state();
    if (current != expected) {
        // Only forward progress: a drive stopped elsewhere is never re-enabled from here.
        enableFailed("ERR NOT READY; CHECK TELEM READY/ENC/FLT");
        return;
    }
    quint16 word = 0;
    DriveState target = DriveState::Unknown;
    switch (current) {
    case DriveState::OperationEnabled:
        next();
        return;
    case DriveState::SwitchOnDisabled: word = Control::Shutdown; target = DriveState::ReadyToSwitchOn; break;
    case DriveState::ReadyToSwitchOn: word = Control::SwitchOn; target = DriveState::SwitchedOn; break;
    case DriveState::SwitchedOn: word = Control::EnableOperation; target = DriveState::OperationEnabled; break;
    default:
        enableFailed("ERR NOT READY; CHECK TELEM READY/ENC/FLT");
        return;
    }
    m_controlword = word;
    sendControlPdo();
    if (!m_open) return;
    write(0x6040, 0, 2, word, Priority::Control, flow, [this, flow, target, next](const SdoResult &result) {
        if (!result.ok) {
            enableFailed(!(m_statusword & Status::ModelConfirmed) ? QByteArray("ERR MOTOR SELECTION REQUIRED; USE MOTOR 1..4")
                                                                    : "ERR NOT READY; CHECK TELEM READY/ENC/FLT (" + hex32(result.abort) + ")");
            return;
        }
        const bool operation = target == DriveState::OperationEnabled;
        // Enable Operation may calibrate first (statusword bit 15) and stays in Switched On meanwhile.
        waitFor([this, target] { return state() == target; }, operation ? EnableMs : StateStepMs,
                [this, flow, target, next] { enableStep(flow, target, next); },
                [this, operation](bool) {
                    const auto reached = state();
                    if (reached == DriveState::Fault || reached == DriveState::FaultReactionActive)
                        enableFailed((operation ? "ERR CALIBRATION FAILED; FLT=" : "ERR FAULT; FLT=") + QByteArray::number(m_faults));
                    else enableFailed("ERR NOT READY; CHECK TELEM READY/ENC/FLT");
                },
                [this, target] {
                    const auto reached = state();
                    return reached == DriveState::Fault || reached == DriveState::FaultReactionActive
                           || (target != DriveState::ReadyToSwitchOn && reached == DriveState::SwitchOnDisabled);
                });
    });
}

void CanSession::enableFailed(const QByteArray &reply)
{
    // An unfinished enable never stays armed.
    m_keepAlive = false;
    m_halt = false;
    m_controlword = Control::DisableVoltage;
    sendDisablePdo(Control::DisableVoltage);
    if (!m_open) return;
    write(0x6040, 0, 2, Control::DisableVoltage, Priority::Control, 0);
    if (m_open) finishCommand(false, reply);
}

void CanSession::ensureMode(qint8 mode, std::function<void()> next)
{
    if (m_mode == mode && m_modeDisplay == mode) {
        next();
        return;
    }
    const int flow = m_flow;
    const qint8 previous = m_modeDisplay == Mode::ProfileVelocity ? Mode::ProfileVelocity : Mode::ProfilePosition;
    const QByteArray error = mode == Mode::ProfileVelocity ? "ERR SPEED MODE FAILED" : "ERR POSITION MODE FAILED";
    // A mode change while enabled starts from the hold position (PP) or zero speed (PV).
    // Keep the halt bit until the drive reports the new mode: a keep-alive PDO in the
    // new layout must not release a paused PP move while the old mode still runs.
    m_halt = true;
    m_mode = mode;
    m_targetVelocity = 0;
    m_targetPosition = m_actualPosition;
    write(0x6060, 0, 1, quint8(mode), Priority::Control, flow, [this, mode, previous, error, next](const SdoResult &result) {
        if (!result.ok) {
            m_mode = previous;
            finishCommand(false, error);
            return;
        }
        waitFor([this, mode] { return m_modeDisplay == mode; }, StateStepMs, [this, next] { m_halt = false; next(); },
                [this, previous, error](bool) { m_mode = previous; finishCommand(false, error); },
                [this] { return state() != DriveState::OperationEnabled; });
    });
}

void CanSession::setpoint(qint32 target, qint64 counts, bool enabledNow)
{
    write(0x607A, 0, 4, quint32(target), Priority::Control, m_flow, [this, target, counts, enabledNow](const SdoResult &result) {
        if (!result.ok) {
            const QByteArray error = result.abort == Abort::Range ? QByteArray("ERR POSITION LIMIT") : sdoError(0x607A, result.abort);
            if (enabledNow) enableFailed(error);
            else finishCommand(false, error);
            return;
        }
        m_halt = false;
        m_targetPosition = target;
        const QByteArray reply = "OK POSITION COUNTS=" + QByteArray::number(counts);
        // New set-point: bit 4 rising edge (bit 5 = apply immediately), acknowledged by statusword bit 12.
        const auto raise = [this, reply] {
            m_controlword = Control::EnableOperation | Control::ChangeImmediately | Control::NewSetpoint;
            sendControlPdo();
            if (!m_open) return;
            waitFor([this] { return bool(m_statusword & Status::SetpointAcknowledge); }, SetpointMs,
                    [this, reply] {
                        m_controlword = Control::EnableOperation;
                        sendControlPdo();
                        if (m_open) finishCommand(true, reply);
                    },
                    [this](bool timedOut) {
                        m_controlword = Control::EnableOperation;
                        sendControlPdo();
                        if (m_open) finishCommand(false, timedOut ? QByteArray("设备未确认位置目标") : QByteArray("ERR POSITION MODE FAILED"));
                    },
                    [this] { return state() != DriveState::OperationEnabled; });
        };
        if (!(m_statusword & Status::SetpointAcknowledge)) {
            raise();
            return;
        }
        m_controlword = Control::EnableOperation;
        sendControlPdo();
        if (!m_open) return;
        waitFor([this] { return !(m_statusword & Status::SetpointAcknowledge); }, SetpointMs, raise, [raise](bool) { raise(); });
    });
}

void CanSession::finishCommand(bool ok, const QByteArray &reply)
{
    if (!m_commandActive) return;
    const auto text = m_commandText;
    m_commandActive = false;
    m_commandText.clear();
    m_commandVerb.clear();
    ++m_flow;
    m_wait.reset();
    emit logMessage(QStringLiteral("接收  %1").arg(QString::fromLatin1(reply)));
    emit commandFinished(QString::fromLatin1(text), ok, QString::fromLatin1(reply));
    if (m_open) startReadback();
}

void CanSession::startReadback()
{
    // An ACK confirms acceptance; only fresh TELEM and PARAMS confirm the device state.
    ++m_readbacks;
    m_holdEmit = true;
    query("TELEM", Priority::Command, true);
    if (m_open) query("PARAMS", Priority::Command, true);
    if (m_open) emit busyChanged(true);
}

void CanSession::startStop(bool arm)
{
    // Disable Voltage goes out before anything else, by PDO and by SDO.
    m_keepAlive = false;
    m_halt = false;
    m_controlword = Control::DisableVoltage;
    sendDisablePdo(Control::DisableVoltage);
    if (!m_open) return;
    m_stopping = true;
    m_fallback = false;
    m_stopReading = true;
    m_stopDeadline = now() + StopConfirmMs;
    m_stopStatus = m_statusCount;
    preemptSdo();
    if (!m_open) return;
    // Local motion the controlword cannot reach: arm motion, or an ARMCAL start still aligning
    // (TELEM: CAN not in control, but enabled or past WAIT). The text STOP over 0x2020 ends it.
    const auto st = m_telemetry.value(QStringLiteral("ST"));
    const bool localMotion = m_telemetry.value(QStringLiteral("CANOWN")) == QLatin1String("0") &&
        (m_telemetry.value(QStringLiteral("EN")) == QLatin1String("1") ||
         (!st.isEmpty() && st != QLatin1String("WAIT") && st != QLatin1String("FAULT")));
    if (m_armActive || arm || localMotion) stopArm();
    if (!m_open) return;
    const int flow = m_flow;
    write(0x6040, 0, 2, Control::DisableVoltage, Priority::Stop, flow, [this, flow](const SdoResult &result) {
        if (!result.ok)
            emit logMessage(QStringLiteral("SDO 写 0x6040 = 0 被拒绝（%1），以状态字确认停机。").arg(abortText(result.abort)));
        read(0x6041, 0, 2, Priority::Stop, flow, [this](const SdoResult &status) {
            m_stopReading = false;
            if (status.ok) receiveStatus(quint16(status.value), std::nullopt);
        });
    });
}

void CanSession::checkStop()
{
    if (!m_stopping) return;
    // Arm motion leaves the statusword in Switch On Disabled: its STOP is confirmed by the
    // 0x2020 reply, or by the NMT Stop fallback (ARM.md §4: NMT Stop also ends it).
    const bool armOpen = (m_armStopPending || m_armStopFailed) && !m_fallback;
    if (!armOpen && m_statusCount > m_stopStatus && disabledState(state())) {
        stopConfirmed();
        return;
    }
    const auto t = now();
    if (t < m_stopDeadline && !(m_armStopFailed && !m_fallback)) return;
    if (!m_fallback) {
        // Fallback: NMT Stop also turns PWM off; NMT Start afterwards restores PDOs.
        m_fallback = true;
        emit logMessage(QStringLiteral("控制字停机 %1 ms 内未确认，发送 NMT 停止。").arg(StopConfirmMs));
        sendNmt(Nmt::Stop);
        if (!m_open) return;
        m_restartAt = t + NmtRestartMs;
        m_stopDeadline = t + StopFallbackMs;
        m_stopStatus = m_statusCount;
        return;
    }
    m_stopping = false;
    fail(QStringLiteral("停止请求未得到设备确认，已断开连接。请检查设备和接线。"));
}

void CanSession::stopConfirmed()
{
    if (m_fallback) emit logMessage(QStringLiteral("NMT 停止后驱动已确认停机。"));
    m_stopping = false;
    m_fallback = false;
    m_stopReading = false;
    m_armStopFailed = false;
    m_keepAlive = false;
    m_controlled = false;
    m_controlword = Control::DisableVoltage;
    finishCommand(true, "OK STOP PWM OFF");
}

void CanSession::releaseControl(const QString &reason)
{
    m_keepAlive = false;
    m_halt = false;
    m_controlled = false;
    m_controlword = Control::DisableVoltage;
    emit logMessage(reason);
}

// ---- Swing arm -----------------------------------------------------------------

void CanSession::setArmActive(bool active)
{
    if (active == m_armActive) return;
    m_armActive = active;
    if (active) {
        m_armTimer.start();
        emit logMessage(QStringLiteral("摆臂运动中：每 %1 ms 读取 0x2021 保活。").arg(ArmKeepAliveMs));
    } else {
        m_armTimer.stop();
    }
}

void CanSession::armKeepAlive()
{
    // Any SDO request feeds the firmware watchdog of arm motion started over 0x2020;
    // a request still queued behind a long transfer is not duplicated.
    if (!m_open || !m_ready || readPending(0x2021)) return;
    read(0x2021, 0, 1, Priority::Control, 0, {}, true);
}

void CanSession::stopArm()
{
    // The drive is in Switch On Disabled during arm motion, so the controlword cannot end it:
    // the text STOP over 0x2020 does, like on RS485.
    setArmActive(false);
    m_armStopPending = true;
    m_armStopFailed = false;
    exchange("STOP", Priority::Stop, 0, false, [this](const SdoResult &result) {
        m_armStopPending = false;
        bool confirmed = false;
        for (const auto &line : result.data.split('\n')) confirmed = confirmed || line.trimmed().startsWith("OK STOP");
        if (!result.ok || !confirmed) {
            m_armStopFailed = true;
            emit logMessage(QStringLiteral("摆臂 STOP 未经 0x2020 确认（%1），改用 NMT 停止。")
                                .arg(result.ok ? QString::fromLatin1(result.data.trimmed()) : abortText(result.abort)));
        }
        checkStop();
    });
}
