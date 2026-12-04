#include "mainwindow.h"
#include "uiscale.h"
#include <QApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QFileInfo>
#include <QIcon>
#include <QPixmap>
#include <QProxyStyle>
#include <QTimer>

class CompactStyle final : public QProxyStyle
{
public:
    CompactStyle() : QProxyStyle(QStringLiteral("Fusion")) {}
    int pixelMetric(PixelMetric metric, const QStyleOption *option = nullptr,
                    const QWidget *widget = nullptr) const override
    {
        const int value = QProxyStyle::pixelMetric(metric, option, widget);
        // Preserve sentinel values used by the native layout engine.
        if (value <= 0)
            return value;
        return qMax(1, UiScale::px(value));
    }
};

int main(int argc,char **argv)
{
    QApplication app(argc,argv);
    app.setStyle(new CompactStyle);
    QFont readableFont=app.font();
    readableFont.setFamilies({QStringLiteral("Noto Sans CJK SC"),QStringLiteral("Source Han Sans SC"),
        QStringLiteral("WenQuanYi Micro Hei"),QStringLiteral("Microsoft YaHei UI")});
    readableFont.setPointSize(10);
    app.setFont(readableFont);
    QCoreApplication::setApplicationName("JointConsole");
    QCoreApplication::setOrganizationName("Huayan");
    app.setWindowIcon(QIcon(QStringLiteral(":/brand/icon.png")));
    QCoreApplication::setApplicationVersion("1.0.8");
    QCommandLineParser parser; parser.setApplicationDescription(QStringLiteral("关节控制台"));
    parser.addHelpOption(); parser.addVersionOption();
    parser.addOption({"demo",QStringLiteral("显示标记清楚的离线演示数据，不打开串口")});
    parser.addOption({"screenshot",QStringLiteral("保存界面截图后退出"),"path"});
    parser.addOption({"window-size",QStringLiteral("界面检查尺寸，如1100x740"),"size"});
    parser.process(app);
    MainWindow window;
    if(parser.isSet("demo")) window.showPreviewData();
    // The offscreen plugin exposes a synthetic small screen; capture the normal layout.
    if(parser.isSet("screenshot") && QGuiApplication::platformName()=="offscreen")
        window.resize(1060,720);
    if(parser.isSet("window-size")) {
        const auto dimensions=parser.value("window-size").split('x');
        if(dimensions.size()!=2)return 2;
        bool widthOk=false,heightOk=false;
        const int width=dimensions[0].toInt(&widthOk),height=dimensions[1].toInt(&heightOk);
        if(!widthOk||!heightOk||width<640||height<440||width>7680||height>4320)return 2;
        window.resize(width,height);
    }
    window.show();
    if(parser.isSet("screenshot")) {
        const auto path=QFileInfo(parser.value("screenshot")).absoluteFilePath();
        QTimer::singleShot(350,&app,[&window,&app,path]{
            QDir().mkpath(QFileInfo(path).absolutePath());
            const bool ok=window.grab().save(path); app.exit(ok?0:2);
        });
    }
    return app.exec();
}
