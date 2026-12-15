#include "slcanbus.h"

#include <QSerialPortInfo>
#include <QThread>
#include <utility>

namespace {
constexpr quint16 CanableVendor = 0x16d0;
constexpr quint16 CanableProduct = 0x117e;
constexpr int ProbeTimeoutMs = 1000;
constexpr int SendStallMs = 650;
constexpr qint64 MaxPendingBytes = 64 * 1024;
constexpr qsizetype MaxLineBytes = 4096;

int hexValue(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

bool diagnostics() { return qEnvironmentVariableIsSet("JOINT_CAN_DIAGNOSTICS"); }

QString openError(const QSerialPort &port)
{
    switch (port.error()) {
    case QSerialPort::PermissionError:
        return QStringLiteral("无权限打开 %1：当前用户须属于 dialout 组（加入后重新登录）").arg(port.portName());
    case QSerialPort::DeviceNotFoundError:
        return QStringLiteral("未找到 CAN 适配器 %1，请重新插拔后刷新").arg(port.portName());
    case QSerialPort::OpenError:
        return QStringLiteral("CAN 适配器 %1 已被其他程序占用").arg(port.portName());
    default:
        return QStringLiteral("无法打开 CAN 适配器 %1：%2").arg(port.portName(), port.errorString());
    }
}
}

SlcanBus::SlcanBus(QObject *parent) : QObject(parent)
{
    qRegisterMetaType<CanFrame>();
    m_probeTimer.setSingleShot(true);
    m_probeTimer.setInterval(ProbeTimeoutMs);
    m_drainTimer.setInterval(50);
    connect(&m_probeTimer, &QTimer::timeout, this, [this] {
        fail(QStringLiteral("CAN 适配器 %1 无应答，请确认是 CANable2（slcan 固件）").arg(m_portName));
    });
    connect(&m_drainTimer, &QTimer::timeout, this, &SlcanBus::checkDrain);
    connect(&m_port, &QSerialPort::errorOccurred, this, [this](QSerialPort::SerialPortError error) {
        if (m_state != State::Closed && m_device == &m_port && error != QSerialPort::NoError
            && error != QSerialPort::TimeoutError)
            fail(QStringLiteral("CAN 适配器连接中断：%1").arg(m_port.errorString()));
    });
}

SlcanBus::~SlcanBus()
{
    release(true);
}

bool SlcanBus::isAdapter(const QSerialPortInfo &info)
{
    return info.hasVendorIdentifier() && info.hasProductIdentifier()
        && info.vendorIdentifier() == CanableVendor && info.productIdentifier() == CanableProduct;
}

QList<SlcanBus::Adapter> SlcanBus::adapters()
{
    QList<Adapter> result;
    for (const auto &info : QSerialPortInfo::availablePorts()) {
        if (!isAdapter(info)) continue;
        Adapter adapter;
        adapter.port = info.portName();
        adapter.description = info.description();
        adapter.serial = info.serialNumber();
        adapter.name = adapter.description.section(QLatin1Char(' '), 0, 0, QString::SectionSkipEmpty);
        if (adapter.name.isEmpty()) adapter.name = QStringLiteral("CANable2");
        result.append(adapter);
    }
    return result;
}

CanAdapterRef SlcanBus::matchAdapter(const CanAdapterRef &previous, const QList<Adapter> &adapters)
{
    if (!previous.serial.isEmpty()) {
        for (const auto &adapter : adapters)
            if (adapter.serial == previous.serial) return {adapter.port, adapter.serial};
        return {};
    }
    for (const auto &adapter : adapters)
        if (adapter.port == previous.port) return {adapter.port, adapter.serial};
    if (adapters.size() == 1) return {adapters.first().port, adapters.first().serial};
    return {};
}

QByteArray SlcanBus::encode(const CanFrame &frame)
{
    if (!validCanFrame(frame)) return {};
    QByteArray line(1, frame.extended ? 'T' : 't');
    line += QByteArray::number(frame.id, 16).toUpper().rightJustified(frame.extended ? 8 : 3, '0');
    line += char('0' + frame.data.size());
    line += frame.data.toHex().toUpper();
    line += '\r';
    return line;
}

bool SlcanBus::decode(const QByteArray &line, CanFrame *frame)
{
    if (line.isEmpty()) return false;
    CanFrame result;
    if (line.at(0) == 'T') result.extended = true;
    else if (line.at(0) != 't') return false;
    const int idLength = result.extended ? 8 : 3;
    if (line.size() < 2 + idLength) return false;
    for (qsizetype i = 1; i < line.size(); ++i)
        if (hexValue(line.at(i)) < 0) return false;
    const int size = hexValue(line.at(1 + idLength));
    if (size > 8 || line.size() != 2 + idLength + 2 * size) return false;
    result.id = line.mid(1, idLength).toUInt(nullptr, 16);
    result.data = QByteArray::fromHex(line.mid(2 + idLength));
    if (!validCanFrame(result)) return false;
    if (frame) *frame = result;
    return true;
}

bool SlcanBus::open(const QString &portName)
{
    release(true);
    m_portName = portName;
    m_port.setPortName(portName);
    m_port.setBaudRate(QSerialPort::Baud115200);
    m_port.setDataBits(QSerialPort::Data8);
    m_port.setParity(QSerialPort::NoParity);
    m_port.setStopBits(QSerialPort::OneStop);
    m_port.setFlowControl(QSerialPort::NoFlowControl);
    if (!m_port.open(QIODevice::ReadWrite)) {
        emit failed(openError(m_port));
        return false;
    }
    m_port.clear();
    begin(&m_port);
    return m_state != State::Closed;
}

bool SlcanBus::openDevice(QIODevice *device)
{
    release(true);
    if (!device || !device->isOpen()) {
        emit failed(QStringLiteral("CAN 适配器不可用"));
        return false;
    }
    m_portName = QStringLiteral("CAN");
    begin(device);
    return m_state != State::Closed;
}

void SlcanBus::begin(QIODevice *device)
{
    m_device = device;
    m_input.clear();
    m_version.clear();
    m_stall.invalidate();
    m_stallReset = false;
    m_state = State::Probing;
    m_connections.append(connect(device, &QIODevice::readyRead, this, &SlcanBus::readAvailable));
    m_connections.append(connect(device, &QIODevice::bytesWritten, this, [this] { m_stall.invalidate(); }));
    m_probeTimer.start();
    // Flush any partial command, close a channel left open, then ask for the firmware version.
    if (!write(QByteArrayLiteral("\r\r\rC\rV\r")))
        return;
    if (m_device && m_device->bytesAvailable() > 0)
        readAvailable();
}

bool SlcanBus::write(const QByteArray &bytes)
{
    if (!m_device) return false;
    if (m_device->bytesToWrite() > MaxPendingBytes) {
        fail(QStringLiteral("CAN 发送队列已满，适配器未及时接收"));
        return false;
    }
    if (m_device->write(bytes) != bytes.size()) {
        fail(QStringLiteral("CAN 发送失败，适配器已断开"));
        return false;
    }
    if (m_device->bytesToWrite() > 0 && !m_stall.isValid()) m_stall.start();
    return true;
}

bool SlcanBus::send(const CanFrame &frame)
{
    if (m_state != State::Open) return false;
    const auto line = encode(frame);
    if (line.isEmpty()) {
        emit logMessage(QStringLiteral("CAN 报文格式无效"));
        return false;
    }
    if (diagnostics()) emit logMessage(QStringLiteral("CAN TX %1").arg(QString::fromLatin1(line.chopped(1))));
    return write(line);
}

bool SlcanBus::resetChannel()
{
    if (m_state != State::Open) return false;
    if (!write(QByteArrayLiteral("C\rS6\rO\r"))) return false;
    emit logMessage(QStringLiteral("CAN 适配器通道已重置（C、S6、O）。"));
    return true;
}

void SlcanBus::checkDrain()
{
    if (m_state != State::Open || !m_device) return;
    if (m_device->bytesToWrite() <= 0) {
        m_stall.invalidate();
        m_stallReset = false;
        return;
    }
    if (!m_stall.isValid()) { m_stall.start(); return; }
    if (m_stall.elapsed() <= SendStallMs) return;
    // First stall: restart the channel and give it one more period; the second one is fatal.
    if (!m_stallReset) {
        m_stallReset = true;
        if (resetChannel() && m_stall.isValid()) m_stall.restart();
        return;
    }
    fail(QStringLiteral("CAN 发送超时，请重新连接适配器"));
}

void SlcanBus::readAvailable()
{
    if (!m_device || m_state == State::Closed) return;
    m_input += m_device->readAll();
    QList<QByteArray> lines;
    for (;;) {
        qsizetype end = -1;
        for (qsizetype i = 0; i < m_input.size(); ++i) {
            const char c = m_input.at(i);
            if (c == '\r' || c == '\n' || c == '\a') { end = i; break; }
        }
        if (end < 0) break;
        const char terminator = m_input.at(end);
        const auto line = m_input.left(end);
        m_input.remove(0, end + 1);
        if (!line.isEmpty()) lines.append(line);
        if (terminator == '\a') lines.append(QByteArray(1, '\a'));
    }
    if (m_input.size() > MaxLineBytes) {
        fail(QStringLiteral("CAN 适配器数据格式错误"));
        return;
    }
    for (const auto &line : lines) {
        if (m_state == State::Closed) return;
        handleLine(line);
    }
}

void SlcanBus::handleLine(const QByteArray &line)
{
    CanFrame frame;
    const bool isFrame = decode(line, &frame);
    if (m_state == State::Probing) {
        // Frames still buffered from a previous session are stale; the first
        // other text line is the version reply.
        if (isFrame || line == "\a") return;
        m_probeTimer.stop();
        m_version = QString::fromLatin1(line).trimmed();
        if (!write(QByteArrayLiteral("S6\rO\r"))) return;
        m_state = State::Open;
        m_drainTimer.start();
        emit logMessage(QStringLiteral("CAN 适配器 %1 已打开 · 固件 %2 · 500 kbit/s").arg(m_portName, m_version));
        emit opened();
        return;
    }
    if (line == "\a") {
        emit logMessage(QStringLiteral("CAN 适配器拒绝了一条命令"));
        return;
    }
    if (!isFrame) {
        if (diagnostics()) emit logMessage(QStringLiteral("CAN 适配器：%1").arg(QString::fromLatin1(line.left(128))));
        return;
    }
    if (diagnostics()) emit logMessage(QStringLiteral("CAN RX %1").arg(QString::fromLatin1(line)));
    emit frameReceived(frame);
}

void SlcanBus::fail(const QString &message)
{
    if (m_state == State::Closed) return;
    release(true);
    emit failed(message);
}

void SlcanBus::release(bool sendClose)
{
    // Mark closed first: a write error while closing must not re-enter fail().
    const bool active = m_state != State::Closed;
    m_state = State::Closed;
    m_probeTimer.stop();
    m_drainTimer.stop();
    m_stall.invalidate();
    m_stallReset = false;
    for (const auto &connection : std::as_const(m_connections)) disconnect(connection);
    m_connections.clear();
    auto *device = m_device;
    m_device = nullptr;
    if (device && device->isOpen() && sendClose && active) {
        // canable2-fw queues frames and handles "C" in the same USB packet before
        // they reach the bus: flush the last frames (e.g. the disable PDO) first.
        if (device == &m_port) {
            m_port.waitForBytesWritten(50);
            QThread::msleep(20);
        }
        device->write(QByteArrayLiteral("C\r"));
        if (device == &m_port) m_port.waitForBytesWritten(50);
    }
    if (m_port.isOpen()) m_port.close();
    m_input.clear();
}

void SlcanBus::close()
{
    const bool active = m_state != State::Closed;
    release(true);
    if (active) emit closed();
}
