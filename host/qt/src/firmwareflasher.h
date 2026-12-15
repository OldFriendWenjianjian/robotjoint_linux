#pragma once
#include <QObject>
#include <QProcess>
#include <QString>
#include <memory>

class QTemporaryDir;
class QTimer;

// Writes the matching firmware through a J-Link with OpenOCD. The matching firmware is
// firmware/ built together with this program (resource :/firmware/foc_joint.hex).
// The image must lie in bank 1 (0x08000000..0x0803FFFF): bank 2 holds the device's
// stores, and 0x0807D000..0x0807FFFF belongs to robot_joint3. That region is read
// before and after writing and must come back unchanged.
class FirmwareFlasher final:public QObject {
    Q_OBJECT
public:
    static constexpr quint32 FlashStart=0x08000000U, Bank1End=0x08040000U;
    static constexpr quint32 ReservedStart=0x0807D000U, ReservedSize=0x3000U;

    explicit FirmwareFlasher(QObject *parent=nullptr);
    ~FirmwareFlasher() override;
    static QString bundledImage() { return QStringLiteral(":/firmware/foc_joint.hex"); }
    // Intel HEX with data only inside bank 1 (and some data at all).
    static bool imageInBank1(const QByteArray &hex,QString *error=nullptr);
    void setImage(const QString &path) { m_image=path; }
    void setProgram(const QString &program) { m_program=program; }   // default: openocd on PATH
    void setTimeout(int milliseconds) { m_timeoutMs=milliseconds; }
    // INFO UID (24 hex digits) of the connected board: the J-Link must sit on that board.
    // Empty: no check (nothing connected; the user confirmed).
    void setExpectedUid(const QString &uid) { m_expectedUid=uid; }
    bool available() const;
    bool running() const { return m_process!=nullptr; }
    void start();
signals:
    void progress(int percent);
    void outputLine(const QString &line);
    void finished(bool ok,const QString &message);
private:
    void readOutput();
    void handleLine(const QByteArray &line);
    void processFinished(int exitCode,QProcess::ExitStatus status);
    void advance(int percent);
    QString failureText(int exitCode) const;
    void finish(bool ok,const QString &message);

    QString m_image=bundledImage();
    QString m_program, m_expectedUid;
    int m_timeoutMs=120000;
    QProcess *m_process=nullptr;
    std::unique_ptr<QTemporaryDir> m_dir;
    QByteArray m_output, m_partial;
    int m_percent=0, m_dumps=0;
    bool m_writing=false, m_timedOut=false;
    QTimer *m_deadline=nullptr, *m_creep=nullptr;
};
