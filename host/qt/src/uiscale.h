#pragma once

#include <QFont>
#include <QRegularExpression>
#include <QString>
#include <QtMath>

namespace UiScale {
inline constexpr qreal factor = 0.8;
inline int px(qreal value) { return qRound(value * factor); }

inline QString stylesheet(const QString &source)
{
    static const QRegularExpression pixels(QStringLiteral("(\\d+(?:\\.\\d+)?)px"));
    QString result;
    qsizetype offset = 0;
    auto matches = pixels.globalMatch(source);
    while (matches.hasNext()) {
        const auto match = matches.next();
        result += source.mid(offset, match.capturedStart() - offset);
        const qreal size = match.captured(1).toDouble();
        result += QString::number(size > 0 ? qMax(1, px(size)) : 0) + QStringLiteral("px");
        offset = match.capturedEnd();
    }
    return result + source.mid(offset);
}

// Custom charts paint in the original coordinate system, then scale once.
inline QFont baseFont(QFont font)
{
    if (font.pixelSize() > 0)
        font.setPixelSize(qRound(font.pixelSize() / factor));
    else
        font.setPointSizeF(font.pointSizeF() / factor);
    return font;
}
} // namespace UiScale
