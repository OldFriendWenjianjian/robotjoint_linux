#pragma once

#include "protocol.h"
#include <QList>
#include <QStringList>

namespace JointParameters {
struct WriteStep {
    QByteArray command;
    JointProtocol::Fields expected;
};

// MTYPE binds a profile to a model; it is never a write command.
QStringList writableKeys();
bool validate(const JointProtocol::Fields &fields, QString *error = nullptr);
QList<WriteStep> writePlan(const JointProtocol::Fields &fields, QString *error = nullptr);
QByteArray toJson(const JointProtocol::Fields &fields, const QString &uid);
bool fromJson(const QByteArray &json, JointProtocol::Fields *fields, QString *error = nullptr);
bool matches(const WriteStep &step, const JointProtocol::Fields &actual, QString *error = nullptr);
}
