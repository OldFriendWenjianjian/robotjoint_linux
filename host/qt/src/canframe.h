#pragma once

#include <QByteArray>
#include <QMetaType>
#include <QString>

// A CAN adapter as the session remembers it: the serial number survives the
// ttyACMx renumbering of a USB re-enumeration.
struct CanAdapterRef { QString port, serial; };

// Classic CAN 2.0 frame (0..8 data bytes). Extended identifiers are only
// received from other bus users and are ignored by the joint session.
struct CanFrame {
    quint32 id = 0;
    QByteArray data;
    bool extended = false;
};
Q_DECLARE_METATYPE(CanFrame)

inline bool validCanFrame(const CanFrame &frame)
{
    return frame.id <= (frame.extended ? 0x1fffffffU : 0x7ffU) && frame.data.size() <= 8;
}
