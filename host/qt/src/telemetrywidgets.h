#pragma once

#include <QColor>
#include <QPointF>
#include <QString>
#include <QVector>
#include <QWidget>

class AngleGauge final : public QWidget
{
public:
    explicit AngleGauge(QWidget *parent = nullptr);
    void setAngles(double motorDegrees, bool motorValid, double outputDegrees, bool outputValid);
    double motorAngle() const { return m_motorAngle; }
    double outputAngle() const { return m_outputAngle; }
    bool outputValid() const { return m_outputValid; }

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    double m_motorAngle = 0.0, m_outputAngle = 0.0;
    bool m_motorValid = false, m_outputValid = false;
};

class TrendPlot final : public QWidget
{
public:
    explicit TrendPlot(const QString &title, const QString &unit,
                       const QColor &color, QWidget *parent = nullptr);
    void appendSample(double seconds, double value);
    void clear();
    void setLive(bool live);

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    QString m_title;
    QString m_unit;
    QColor m_color;
    QVector<QPointF> m_samples;
    bool m_live = false;
};
