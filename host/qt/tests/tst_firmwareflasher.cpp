#include "firmwareflasher.h"
#include <QFile>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QtTest>
#include <algorithm>

namespace {
// One Intel HEX record with its checksum.
QByteArray record(quint8 type,quint16 offset,const QByteArray &data)
{
    QByteArray raw;
    raw.append(char(data.size())).append(char(offset>>8)).append(char(offset&0xFF)).append(char(type)).append(data);
    quint8 sum=0;
    for(char c:raw) sum=quint8(sum+quint8(c));
    raw.append(char(quint8(0x100-sum)));
    return ':'+raw.toHex().toUpper()+"\r\n";
}
QByteArray image(quint32 address,int bytes)
{
    return record(0x04,0,QByteArray().append(char(address>>24)).append(char((address>>16)&0xFF)))+
           record(0x00,quint16(address&0xFFFF),QByteArray(bytes,'\x5A'))+record(0x01,0,{});
}
// Stands in for OpenOCD: prints what OpenOCD prints and writes the region dumps the script asks for.
const char *fake=R"SH(#!/bin/sh
mode="${FAKE_OPENOCD_MODE:-ok}"
[ -n "$FAKE_OPENOCD_ARGS" ] && echo "$@" > "$FAKE_OPENOCD_ARGS"
[ -n "$FAKE_OPENOCD_SCRIPT" ] && cp flash.tcl "$FAKE_OPENOCD_SCRIPT"
echo "Info : J-Link V9 compiled Jan  1 2025 00:00:00"
[ "$mode" = nojlink ] && { echo "Error: No J-Link device found."; exit 1; }
echo "Info : VTarget = 3.300 V"
[ "$mode" = running ] && { echo "JOINT: motor output enabled"; echo "flash.tcl:2: Error: motor running"; exit 1; }
[ "$mode" = otherboard ] && { echo "JOINT: other board"; echo "flash.tcl:3: Error: other board"; exit 1; }
head -c 12288 /dev/zero > before.bin; echo "dumped 12288 bytes in 0.100000s (120.0 KiB/s)"
echo "** Programming Started **"
[ "$mode" = hang ] && sleep 30
echo "** Programming Finished **"
echo "** Verify Started **"
[ "$mode" = verify ] && { echo "** Verify Failed **"; echo "shutdown command invoked"; exit 1; }
echo "** Verified OK **"
if [ "$mode" = reserved ]; then head -c 12287 /dev/zero > after.bin; printf x >> after.bin
else head -c 12288 /dev/zero > after.bin; fi
echo "dumped 12288 bytes in 0.100000s (120.0 KiB/s)"
exit 0
)SH";
}

class FirmwareFlasherTest:public QObject {
    Q_OBJECT
    QTemporaryDir m_dir;
    QString m_fake, m_image;
    struct Result { bool ok=false; QString message; QList<int> progress; };
    Result run(const QByteArray &mode,int timeout=10000,const QString &uid={})
    {
        qputenv("FAKE_OPENOCD_MODE",mode);
        FirmwareFlasher flasher; flasher.setProgram(m_fake); flasher.setImage(m_image); flasher.setTimeout(timeout);
        flasher.setExpectedUid(uid);
        Result r;
        connect(&flasher,&FirmwareFlasher::progress,this,[&r](int p){ r.progress.append(p); });
        QSignalSpy done(&flasher,&FirmwareFlasher::finished);
        flasher.start();
        if(done.isEmpty()) done.wait(timeout+5000);
        if(done.size()==1){ r.ok=done.first().at(0).toBool(); r.message=done.first().at(1).toString(); }
        if(flasher.running()) r.message=QStringLiteral("still running");
        return r;
    }
private slots:
    void initTestCase()
    {
#ifdef Q_OS_WIN
        QSKIP("the fake OpenOCD is a shell script");
#endif
        QVERIFY(m_dir.isValid());
        m_fake=m_dir.filePath("openocd");
        QFile f(m_fake); QVERIFY(f.open(QIODevice::WriteOnly)); f.write(fake); f.close();
        QVERIFY(f.setPermissions(QFile::ReadOwner|QFile::WriteOwner|QFile::ExeOwner));
        m_image=m_dir.filePath("foc_joint.hex");
        QFile i(m_image); QVERIFY(i.open(QIODevice::WriteOnly)); i.write(image(0x08000000U,16)); i.close();
    }
    void imagesOnlyInBank1()
    {
        QString why;
        QVERIFY(FirmwareFlasher::imageInBank1(image(0x08000000U,16),&why));
        QVERIFY(FirmwareFlasher::imageInBank1(image(0x0803FFF0U,16)));
        QVERIFY(!FirmwareFlasher::imageInBank1(image(0x0803FFF8U,16),&why));    // runs into bank 2
        QVERIFY(why.contains("0x0803FFFF"));
        QVERIFY(!FirmwareFlasher::imageInBank1(image(FirmwareFlasher::ReservedStart,16)));
        QVERIFY(!FirmwareFlasher::imageInBank1(image(0x07FFFFF0U,16)));
        QByteArray broken=image(0x08000000U,16); broken[12]=broken[12]=='0'?'1':'0';
        QVERIFY(!FirmwareFlasher::imageInBank1(broken,&why)); QVERIFY(why.contains(QStringLiteral("校验和")));
        QVERIFY(!FirmwareFlasher::imageInBank1(record(0x01,0,{})));               // nothing to write
        QVERIFY(!FirmwareFlasher::imageInBank1("not a hex file\n"));
        QVERIFY(!FirmwareFlasher::imageInBank1(image(0x08000000U,16).replace(":00000001FF","")));
    }
    void writesVerifiesAndChecksTheReservedRegion()
    {
        const QString args=m_dir.filePath("args.txt"), script=m_dir.filePath("flash.tcl");
        qputenv("FAKE_OPENOCD_ARGS",args.toLocal8Bit()); qputenv("FAKE_OPENOCD_SCRIPT",script.toLocal8Bit());
        const auto r=run("ok");
        qunsetenv("FAKE_OPENOCD_ARGS"); qunsetenv("FAKE_OPENOCD_SCRIPT");
        QVERIFY2(r.ok,qPrintable(r.message));
        QCOMPARE(r.progress.last(),100);
        QVERIFY(std::is_sorted(r.progress.begin(),r.progress.end()));
        QFile a(args); QVERIFY(a.open(QIODevice::ReadOnly));
        QCOMPARE(a.readAll().trimmed(),QByteArray("-f interface/jlink.cfg -c transport select swd -f target/stm32g4x.cfg -f flash.tcl"));
        QFile s(script); QVERIFY(s.open(QIODevice::ReadOnly));
        const QByteArray tcl=s.readAll();
        QVERIFY(tcl.contains("dump_image before.bin 0x807d000 0x3000"));
        QVERIFY(tcl.indexOf("read_memory 0x40012C44 32 1] & 0x8000")<tcl.indexOf("dump_image before.bin"));
        QVERIFY(tcl.indexOf("dump_image before.bin")<tcl.indexOf("program foc_joint.hex verify"));
        QVERIFY(tcl.indexOf("program foc_joint.hex verify")<tcl.indexOf("dump_image after.bin 0x807d000 0x3000"));
        QVERIFY(tcl.contains("reset run"));
    }
    void flashesOnlyTheConnectedBoard()
    {
        // The connected board's UID is checked before anything is read or written.
        const QString script=m_dir.filePath("uid.tcl");
        qputenv("FAKE_OPENOCD_SCRIPT",script.toLocal8Bit());
        auto r=run("ok",10000,QStringLiteral("004B00255950501720383137"));
        qunsetenv("FAKE_OPENOCD_SCRIPT");
        QVERIFY(r.ok);
        QFile s(script); QVERIFY(s.open(QIODevice::ReadOnly));
        const QByteArray tcl=s.readAll();
        QVERIFY(tcl.contains("set uid [read_memory 0x1FFF7590 32 3]"));
        QVERIFY(tcl.contains("[lindex $uid 0] != 0x004B0025 || [lindex $uid 1] != 0x59505017 || [lindex $uid 2] != 0x20383137"));
        QVERIFY(tcl.indexOf("0x1FFF7590")<tcl.indexOf("dump_image before.bin"));
        // Nothing connected, or no usable UID: no check.
        qputenv("FAKE_OPENOCD_SCRIPT",script.toLocal8Bit());
        r=run("ok",10000,QStringLiteral("XYZ"));
        qunsetenv("FAKE_OPENOCD_SCRIPT");
        QVERIFY(r.ok);
        QFile n(script); QVERIFY(n.open(QIODevice::ReadOnly));
        QVERIFY(!n.readAll().contains("0x1FFF7590"));
    }
    void reportsWhatWentWrong()
    {
        auto r=run("nojlink"); QVERIFY(!r.ok); QCOMPARE(r.message,QStringLiteral("未检测到 J-Link"));
        r=run("verify"); QVERIFY(!r.ok); QCOMPARE(r.message,QStringLiteral("校验失败"));
        r=run("running"); QVERIFY(!r.ok); QCOMPARE(r.message,QStringLiteral("请先停机再烧写固件"));
        r=run("otherboard",10000,QStringLiteral("004900425950501720383137")); QVERIFY(!r.ok);
        QCOMPARE(r.message,QStringLiteral("J-Link 接在另一块板子上，不是当前连接的这块"));
        r=run("reserved"); QVERIFY(!r.ok); QCOMPARE(r.message,QStringLiteral("保留区被改动"));
        r=run("hang",500); QVERIFY(!r.ok); QCOMPARE(r.message,QStringLiteral("烧写超时"));
    }
    void refusesBeforeStarting()
    {
        FirmwareFlasher flasher; flasher.setProgram(m_fake);
        QSignalSpy done(&flasher,&FirmwareFlasher::finished);
        flasher.setImage(m_dir.filePath("missing.hex")); QVERIFY(!flasher.available());
        flasher.start(); QCOMPARE(done.size(),1); QCOMPARE(done.last().at(1).toString(),QStringLiteral("没有配套固件"));
        const QString outside=m_dir.filePath("outside.hex");
        QFile o(outside); QVERIFY(o.open(QIODevice::WriteOnly)); o.write(image(FirmwareFlasher::ReservedStart,16)); o.close();
        flasher.setImage(outside); flasher.start();
        QCOMPARE(done.size(),2); QVERIFY(done.last().at(1).toString().contains("0x0803FFFF"));
        QVERIFY(!flasher.running());
        flasher.setImage(m_image); flasher.setProgram(m_dir.filePath("no-such-openocd")); flasher.start();
        if(done.size()<3) done.wait(5000);
        QCOMPARE(done.size(),3); QCOMPARE(done.last().at(1).toString(),QStringLiteral("OpenOCD 无法启动"));
        QVERIFY(!flasher.running());
    }
};
QTEST_GUILESS_MAIN(FirmwareFlasherTest)
#include "tst_firmwareflasher.moc"
