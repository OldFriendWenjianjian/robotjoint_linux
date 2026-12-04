#include "telemetrywidgets.h"
#include "uiscale.h"

#include <QFontMetrics>
#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kWindowSeconds = 20.0;
constexpr qsizetype kMaximumSamples = 600;

const QColor kText(33, 49, 66);
const QColor kMuted(112, 126, 142);
const QColor kBorder(220, 227, 234);
const QColor kGrid(233, 238, 243);
const QColor kBlue(37, 137, 220);

QPointF polarPoint(const QPointF &center, double radius, double degrees)
{
    const double radians = degrees * kPi / 180.0;
    return center + QPointF(std::sin(radians) * radius,
                            -std::cos(radians) * radius);
}

QString axisNumber(double value, double span)
{
    if (std::abs(value) < std::abs(span) * 1e-10)
        value = 0.0;
    if (std::abs(value) >= 1e6 || (span > 0.0 && span < 0.001))
        return QString::number(value, 'g', 4);
    const int decimals = span >= 40.0 ? 0 : span >= 4.0 ? 1 : span >= 0.4 ? 2 : 3;
    return QString::number(value, 'f', decimals);
}

void drawPanel(QPainter &painter, const QRectF &rect)
{
    painter.setPen(QPen(kBorder, 1.0));
    painter.setBrush(Qt::white);
    painter.drawRoundedRect(rect.adjusted(0.5, 0.5, -0.5, -0.5), 7.0, 7.0);
}
} // namespace

AngleGauge::AngleGauge(QWidget *parent) : QWidget(parent)
{
    setMinimumSize(160,180);
    setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Expanding);
    setAccessibleName(QStringLiteral("电机绝对角与输出轴位置仪表"));
}

void AngleGauge::setAngles(double motorDegrees, bool motorValid, double outputDegrees, bool outputValid)
{
    const auto normalized=[](double degrees){
        double angle=std::fmod(degrees,360.0);
        return angle<0.0?angle+360.0:angle;
    };
    m_motorValid=motorValid&&std::isfinite(motorDegrees);
    m_outputValid=outputValid&&std::isfinite(outputDegrees);
    if(m_motorValid)m_motorAngle=normalized(motorDegrees);
    if(m_outputValid)m_outputAngle=normalized(outputDegrees);
    setAccessibleDescription(QStringLiteral("电机绝对角：%1；输出轴单圈位置：%2")
        .arg(m_motorValid?QString::number(m_motorAngle,'f',3)+QStringLiteral("度"):QStringLiteral("无效"),
             m_outputValid?QString::number(m_outputAngle,'f',3)+QStringLiteral("度"):QStringLiteral("无效")));
    update();
}

void AngleGauge::paintEvent(QPaintEvent *event)
{
    Q_UNUSED(event);
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    
    const qreal logicalWidth = width();
    const qreal logicalHeight = height();
    const QFont baseFont = font();
    painter.setFont(baseFont);
    const QRectF dialArea(8.0, 5.0, logicalWidth - 16.0, logicalHeight - 44.0);
    const QPointF center = dialArea.center();
    const double radius = std::max(12.0, std::min(dialArea.width(), dialArea.height()) * 0.5);
    painter.setPen(QPen((m_motorValid||m_outputValid) ? kBlue : kBorder, 2.0));
    painter.setBrush(QColor(251, 253, 255));
    painter.drawEllipse(center, radius, radius);

    QFont tickFont = baseFont;
    tickFont.setPointSizeF(9.0);
    painter.setFont(tickFont);
    for (int i = 0; i < 72; ++i) {
        const bool major = i % 9 == 0;
        const bool medium = i % 3 == 0;
        const double length = major ? 10.0 : medium ? 6.0 : 3.5;
        painter.setPen(QPen(major ? kText : kMuted, major ? 1.5 : 0.8));
        painter.drawLine(polarPoint(center, radius - 2.0, i * 5.0),
                         polarPoint(center, radius - 2.0 - length, i * 5.0));
        if (major && (radius >= 65.0 || i % 18 == 0)) {
            const QPointF labelCenter = polarPoint(center, std::max(18.0, radius - 20.0), i * 5.0);
            painter.drawText(QRectF(labelCenter.x() - 18.0, labelCenter.y() - 9.0, 36.0, 18.0),
                             Qt::AlignCenter, QString::number(i * 5));
        }
    }

    if(m_motorValid) {
        painter.setPen(QPen(kBlue,2.5,Qt::SolidLine,Qt::RoundCap));
        painter.drawLine(center,polarPoint(center,radius*0.82,m_motorAngle));
        painter.setPen(Qt::NoPen);painter.setBrush(kBlue);
        painter.drawEllipse(polarPoint(center,radius*0.82,m_motorAngle),3.0,3.0);
    }
    if (m_outputValid) {
        QPainterPath needle;
        needle.moveTo(polarPoint(center, radius * 0.66, m_outputAngle));
        needle.lineTo(polarPoint(center, 4.0, m_outputAngle + 90.0));
        needle.lineTo(polarPoint(center, radius * 0.12, m_outputAngle + 180.0));
        needle.lineTo(polarPoint(center, 4.0, m_outputAngle - 90.0));
        needle.closeSubpath();
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(220, 64, 69));
        painter.drawPath(needle);
        painter.setBrush(QColor(190, 45, 52));
        painter.drawEllipse(center, 4.0, 4.0);
    } else if(!m_motorValid) {
        painter.setPen(kMuted);
        painter.drawText(QRectF(center.x() - 25.0, center.y() - 12.0, 50.0, 24.0),
                         Qt::AlignCenter, QStringLiteral("--"));
    }

    QFont valueFont = baseFont;
    valueFont.setPointSizeF(11.0);
    valueFont.setBold(true);
    painter.setFont(valueFont);
    painter.setPen(m_outputValid ? QColor(190,45,52) : kMuted);
    painter.drawText(QRectF(4.0, logicalHeight - 32.0, logicalWidth - 8.0, 28.0),
                     Qt::AlignCenter,
                     m_outputValid ? QStringLiteral("输出轴 %1°").arg(m_outputAngle, 0, 'f', 3)
                                   : QStringLiteral("输出轴 — °"));
}

TrendPlot::TrendPlot(const QString &title, const QString &unit,
                     const QColor &color, QWidget *parent)
    : QWidget(parent), m_title(title), m_unit(unit), m_color(color)
{
    setMinimumSize(160,180);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setAccessibleName(title);
    m_samples.reserve(kMaximumSamples);
}

void TrendPlot::appendSample(double seconds, double value)
{
    if (!std::isfinite(seconds) || !std::isfinite(value) || seconds < 0.0)
        return;
    // A restarted acquisition may have a new elapsed-time origin.
    if (!m_samples.isEmpty() && seconds < m_samples.constLast().x())
        m_samples.clear();
    if (!m_samples.isEmpty() && seconds == m_samples.constLast().x())
        m_samples.last().setY(value);
    else
        m_samples.append(QPointF(seconds, value));
    if (m_samples.size() > kMaximumSamples)
        m_samples.remove(0, m_samples.size() - kMaximumSamples);
    update();
}

void TrendPlot::clear()
{
    m_samples.clear();
    update();
}

void TrendPlot::setLive(bool live)
{
    if (m_live == live)
        return;
    m_live = live;
    update();
}

void TrendPlot::paintEvent(QPaintEvent *event)
{
    Q_UNUSED(event);
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    
    const qreal logicalWidth = width();
    const qreal logicalHeight = height();
    const QFont baseFont = font();
    painter.setFont(baseFont);
    drawPanel(painter, QRectF(0.0, 0.0, logicalWidth, logicalHeight));

    QFont titleFont = baseFont;
    titleFont.setBold(true);
    painter.setFont(titleFont);
    painter.setPen(kText);
    painter.drawText(QRectF(16.0, 10.0, logicalWidth - 32.0, 24.0),
                     Qt::AlignLeft | Qt::AlignVCenter, m_title);

    QFont valueFont = baseFont;
    valueFont.setPointSizeF(12.0);
    valueFont.setBold(true);
    painter.setFont(valueFont);
    painter.setPen(m_live ? m_color : kMuted);
    const QString valueLabel = m_samples.isEmpty()
        ? QStringLiteral("-- %1").arg(m_unit)
        : QStringLiteral("%1 %2").arg(m_samples.constLast().y(), 0, 'f', 3).arg(m_unit);
    painter.drawText(QRectF(16.0, 35.0, logicalWidth - 32.0, 25.0),
                     Qt::AlignLeft | Qt::AlignVCenter, valueLabel);

    const double endSeconds = m_samples.isEmpty()
        ? kWindowSeconds : std::max(kWindowSeconds, m_samples.constLast().x());
    const double startSeconds = endSeconds - kWindowSeconds;
    double minimum = std::numeric_limits<double>::infinity();
    double maximum = -std::numeric_limits<double>::infinity();
    for (const QPointF &point : m_samples) {
        if (point.x() >= startSeconds) {
            minimum = std::min(minimum, point.y());
            maximum = std::max(maximum, point.y());
        }
    }
    if (!std::isfinite(minimum) || !std::isfinite(maximum)) {
        minimum = -1.0;
        maximum = 1.0;
    } else {
        const double padding = std::max({(maximum - minimum) * 0.12,
                                         std::abs(maximum) * 0.01,
                                         std::abs(minimum) * 0.01, 0.001});
        minimum -= padding;
        maximum += padding;
    }
    const double span = maximum - minimum;

    QFont axisFont = baseFont;
    axisFont.setPointSizeF(10.0);
    painter.setFont(axisFont);
    const QFontMetrics metrics(axisFont);
    int labelWidth = 0;
    for (int tick = 0; tick <= 4; ++tick)
        labelWidth = std::max(labelWidth, metrics.horizontalAdvance(axisNumber(minimum + span * tick / 4.0, span)));
    const double leftMargin = std::min(logicalWidth * 0.35, std::max(44.0, labelWidth + 15.0));
    const QRectF plot(leftMargin, 72.0, logicalWidth - leftMargin - 20.0, logicalHeight - 114.0);

    const int verticalTicks = plot.height() < 100.0 ? 2 : 4;
    for (int tick = 0; tick <= verticalTicks; ++tick) {
        const double fraction = tick / double(verticalTicks);
        const double y = plot.bottom() - plot.height() * fraction;
        painter.setPen(QPen(kGrid, 1.0));
        painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y));
        painter.setPen(kMuted);
        painter.drawText(QRectF(3.0, y - 9.0, plot.left() - 10.0, 18.0),
                         Qt::AlignRight | Qt::AlignVCenter,
                         axisNumber(minimum + span * fraction, span));
    }
    const int horizontalTicks = plot.width() < 200.0 ? 2 : 4;
    for (int tick = 0; tick <= horizontalTicks; ++tick) {
        const double fraction = tick / double(horizontalTicks);
        const double x = plot.left() + plot.width() * fraction;
        painter.setPen(QPen(kGrid, 1.0));
        painter.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()));
        painter.setPen(kMuted);
        painter.drawText(QRectF(x - 24.0, plot.bottom() + 5.0, 48.0, 16.0),
                         Qt::AlignCenter,
                         QString::number(startSeconds + kWindowSeconds * fraction, 'f', 0));
    }
    painter.setPen(QPen(kBorder, 1.0));
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(plot);
    painter.setPen(kMuted);
    painter.drawText(QRectF(plot.left(), logicalHeight - 20.0, plot.width(), 15.0),
                     Qt::AlignRight | Qt::AlignVCenter, QStringLiteral("时间 / s"));

    if (m_samples.isEmpty()) {
        painter.setPen(kMuted);
        painter.setFont(baseFont);
        painter.drawText(plot, Qt::AlignCenter, QStringLiteral("等待实时采样"));
        return;
    }

    const auto toPlot = [&](const QPointF &point) {
        return QPointF(plot.left() + (point.x() - startSeconds) / kWindowSeconds * plot.width(),
                       plot.bottom() - (point.y() - minimum) / span * plot.height());
    };
    painter.save();
    painter.setClipRect(plot.adjusted(-1.0, -1.0, 1.0, 1.0));
    QPainterPath line;
    bool started = false;
    for (qsizetype i = 0; i < m_samples.size(); ++i) {
        // Preserve one point preceding the window to keep its boundary continuous.
        if (m_samples.at(i).x() < startSeconds &&
            i + 1 < m_samples.size() && m_samples.at(i + 1).x() < startSeconds)
            continue;
        const QPointF point = toPlot(m_samples.at(i));
        if (!started) {
            line.moveTo(point);
            started = true;
        } else {
            line.lineTo(point);
        }
    }
    QColor traceColor = m_color;
    if (!m_live)
        traceColor.setAlpha(100);
    painter.setPen(QPen(traceColor, 1.8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.setBrush(Qt::NoBrush);
    painter.drawPath(line);
    painter.setPen(Qt::NoPen);
    painter.setBrush(traceColor);
    painter.drawEllipse(toPlot(m_samples.constLast()), 2.8, 2.8);
    painter.restore();

    if (!m_live) {
        const QString staleText = QStringLiteral("数据已过期");
        painter.setFont(axisFont);
        const double badgeWidth = QFontMetrics(axisFont).horizontalAdvance(staleText) + 16.0;
        const QRectF badge(plot.right() - badgeWidth - 6.0, plot.top() + 6.0, badgeWidth, 23.0);
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(255, 247, 229, 240));
        painter.drawRoundedRect(badge, 4.0, 4.0);
        painter.setPen(QColor(153, 105, 24));
        painter.drawText(badge, Qt::AlignCenter, staleText);
    }
}
