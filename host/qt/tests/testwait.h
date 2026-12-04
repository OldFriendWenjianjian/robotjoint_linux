#pragma once

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QTimer>
#include <functional>

// QTest::qWait / qWaitFor sleep 10 ms between event passes, which turns every
// simulated SDO round trip into ~10 ms. These wait without sleeping.
inline bool waitUntil(const std::function<bool()> &done, int ms)
{
    QTimer wake;
    wake.start(1);
    QElapsedTimer elapsed;
    elapsed.start();
    while (!done()) {
        if (elapsed.elapsed() >= ms) return false;
        QCoreApplication::processEvents(QEventLoop::WaitForMoreEvents);
    }
    return true;
}

inline void spin(int ms)
{
    waitUntil([] { return false; }, ms);
}
