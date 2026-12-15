#include "parameterprofile.h"

#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QJsonValue>
#include <QSet>
#include <cmath>

namespace JointParameters {
namespace {
constexpr qsizetype MaxFileSize = 64 * 1024;

bool fail(QString *error, const QString &message)
{
    if (error) *error = message;
    return false;
}

bool integer(const QString &text, qint64 *value)
{
    bool ok = false;
    const qint64 number = text.toLongLong(&ok, 10);
    if (!ok || QString::number(number) != text) return false;
    if (value) *value = number;
    return true;
}

QStringList profileKeys()
{
    auto keys = writableKeys();
    keys.prepend(QStringLiteral("MTYPE"));
    return keys;
}

// QJson normalizes 1.0 and 1e0 to integers. Check the original tokens so a
// profile has one precise numeric representation, including the version.
bool canonicalNumbers(const QByteArray &json)
{
    bool inString = false;
    bool escaped = false;
    for (qsizetype i = 0; i < json.size(); ++i) {
        const char c = json.at(i);
        if (inString) {
            if (escaped) escaped = false;
            else if (c == '\\') escaped = true;
            else if (c == '"') inString = false;
            continue;
        }
        if (c == '"') { inString = true; continue; }
        if (c != '-' && (c < '0' || c > '9')) continue;
        const qsizetype begin = i;
        while (i < json.size()) {
            const char next = json.at(i);
            if (next == ',' || next == '}' || next == ']' || next == ' ' ||
                next == '\t' || next == '\r' || next == '\n') break;
            ++i;
        }
        if (!integer(QString::fromLatin1(json.mid(begin, i - begin)), nullptr)) return false;
        --i;
    }
    return true;
}

bool uidValid(const QString &uid)
{
    if (uid.size() > 128) return false;
    for (const QChar c : uid) {
        if (!c.isPrint()) return false;
    }
    return true;
}
}

QStringList writableKeys()
{
    return {"SKP", "SKI", "PPK", "SWIN", "ICC", "ICP", "IPT", "IRT",
            "IRATE", "IFRATE", "PVEL", "PLIM", "PMIN", "PMAX", "PERF", "VLIM", "SMOD"};
}

bool validate(const JointProtocol::Fields &fields, QString *error)
{
    if (error) error->clear();
    QMap<QString, qint64> values;
    for (const auto &key : profileKeys()) {
        qint64 value = 0;
        if (!fields.contains(key)) return fail(error, QStringLiteral("参数文件缺少 %1。").arg(key));
        if (!integer(fields.value(key), &value))
            return fail(error, QStringLiteral("参数 %1 必须为十进制整数。").arg(key));
        values.insert(key, value);
    }
    const auto range = [&](const QString &key, qint64 minimum, qint64 maximum) {
        return values.value(key) >= minimum && values.value(key) <= maximum;
    };
    struct Bound { const char *key; qint64 minimum; qint64 maximum; };
    const Bound bounds[] = {
        {"MTYPE", 1, 4}, {"SKP", 500, 5000}, {"SKI", 0, 10000}, {"PPK", 4, 55},
        {"ICC", 200, 40000}, {"ICP", 200, 40000}, {"IPT", 0, 1000}, {"IRT", 500, 10000},
        {"IRATE", 100, 20000}, {"IFRATE", 100, 20000}, {"PVEL", 1, 3570},
        {"PLIM", 0, 1}, {"PMIN", -1000000000, 1000000000},
        {"PMAX", -1000000000, 1000000000}, {"PERF", 0, 1},
        {"VLIM", 20, 1350}, {"SMOD", 40, 200}
    };
    for (const auto &bound : bounds) {
        if (!range(QLatin1String(bound.key), bound.minimum, bound.maximum))
            return fail(error, QStringLiteral("参数 %1 超出范围 %2～%3。")
                        .arg(QLatin1String(bound.key)).arg(bound.minimum).arg(bound.maximum));
    }
    if (values["SWIN"] != 10 && values["SWIN"] != 20 && values["SWIN"] != 40)
        return fail(error, QStringLiteral("速度测量窗口须为 10、20 或 40 ms。"));
    if (values["ICP"] > JointProtocol::motorCurrentLimit(values["MTYPE"]))
        return fail(error, QStringLiteral("电流上限超过该型号电机的满值（%1 mA）。")
                               .arg(JointProtocol::motorCurrentLimit(values["MTYPE"])));
    if (values["ICC"] > values["ICP"])
        return fail(error, QStringLiteral("峰值电流上限不能低于连续电流上限。"));
    if (values["IRATE"] % 100 || values["IFRATE"] % 100)
        return fail(error, QStringLiteral("电流斜率须为 100 mA/s 的整数倍。"));
    if (values["PMIN"] >= values["PMAX"])
        return fail(error, QStringLiteral("位置下限必须小于位置上限。"));
    const bool performance = values["PERF"] == 1;
    const bool ue9017 = values["MTYPE"] <= 2;
    const qint64 speedLimit = performance ? (ue9017 ? 3020 : 3570) : 2500;
    const qint64 voltageLimit = performance ? (ue9017 ? 1350 : 1154) : 1000;
    if (values["PVEL"] > speedLimit)
        return fail(error, QStringLiteral("位置速度超过该型号和运行配置的上限 %1 rpm。").arg(speedLimit));
    if (values["VLIM"] > voltageLimit)
        return fail(error, QStringLiteral("电压矢量上限超过该型号和运行配置的上限 %1‰。").arg(voltageLimit));
    return true;
}

QList<WriteStep> writePlan(const JointProtocol::Fields &fields, QString *error)
{
    if (!validate(fields, error)) return {};
    QList<WriteStep> plan;
    const auto append = [&](const QByteArray &name, const QStringList &keys) {
        WriteStep step{name, {{"MTYPE", fields.value("MTYPE")}}};
        for (const auto &key : keys) {
            step.command += ' ' + fields.value(key).toLatin1();
            step.expected.insert(key, fields.value(key));
        }
        plan.append(step);
    };
    // PERF resets VLIM and may clamp PVEL. Set it before both dependent values.
    append("PERF", {"PERF"});
    append("TUNE", {"SKP", "SKI", "PPK", "SWIN"});
    append("CURRENT", {"ICC", "ICP", "IPT", "IRT", "IRATE", "IFRATE"});
    append("PVEL", {"PVEL"});
    append("VLIM", {"VLIM"});
    append("STARTMOD", {"SMOD"});
    if (fields.value("PLIM") == "1") {
        append("LIMIT", {"PMIN", "PMAX"});
        plan.last().expected.insert("PLIM", "1");
    } else {
        // LIMIT OFF restores firmware bounds; imported disabled bounds are not
        // written and must not be treated as a failed readback.
        plan.append({"LIMIT OFF", {{"MTYPE", fields.value("MTYPE")}, {"PLIM", "0"}}});
    }
    return plan;
}

QByteArray toJson(const JointProtocol::Fields &fields, const QString &uid)
{
    if (!validate(fields) || !uidValid(uid)) return {};
    QJsonObject parameters;
    for (const auto &key : profileKeys())
        parameters.insert(key, QJsonValue(fields.value(key).toLongLong()));
    const QJsonObject root{{"format", "huayan-joint-parameters"}, {"version", 1},
                           {"sourceUid", uid}, {"parameters", parameters}};
    return QJsonDocument(root).toJson(QJsonDocument::Indented);
}

bool fromJson(const QByteArray &json, JointProtocol::Fields *fields, QString *error)
{
    if (error) error->clear();
    if (!fields) return fail(error, QStringLiteral("参数接收位置无效。"));
    if (json.size() > MaxFileSize) return fail(error, QStringLiteral("参数文件不能超过 64 KiB。"));
    QJsonParseError parseError;
    const auto document = QJsonDocument::fromJson(json, &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject())
        return fail(error, QStringLiteral("参数文件不是有效的 JSON 对象。"));
    const auto root = document.object();
    if (root.value("format") != QJsonValue("huayan-joint-parameters"))
        return fail(error, QStringLiteral("请选择华研关节参数文件；原版软件参数文件不能直接导入。"));
    if (!root.value("version").isDouble() || root.value("version").toDouble() != 1)
        return fail(error, QStringLiteral("不支持此参数文件版本。"));
    if (!canonicalNumbers(json))
        return fail(error, QStringLiteral("参数文件仅接受十进制整数，不接受小数或指数。"));
    const QSet<QString> rootKeys{"format", "version", "sourceUid", "parameters"};
    for (const auto &key : root.keys()) {
        if (!rootKeys.contains(key)) return fail(error, QStringLiteral("参数文件包含未知字段 %1。").arg(key));
    }
    if (root.size() != rootKeys.size() || !root.value("sourceUid").isString() ||
        !uidValid(root.value("sourceUid").toString()) || !root.value("parameters").isObject())
        return fail(error, QStringLiteral("参数文件字段不完整或格式不正确。"));
    const auto parameters = root.value("parameters").toObject();
    const auto keys = profileKeys();
    for (const auto &key : parameters.keys()) {
        if (!keys.contains(key)) return fail(error, QStringLiteral("参数文件包含不允许导入的字段 %1。").arg(key));
    }
    JointProtocol::Fields candidate;
    for (const auto &key : keys) {
        if (!parameters.contains(key)) return fail(error, QStringLiteral("参数文件缺少 %1。").arg(key));
        const auto value = parameters.value(key);
        const double number = value.toDouble();
        if (!value.isDouble() || !std::isfinite(number) || std::floor(number) != number ||
            number < -1000000000.0 || number > 1000000000.0)
            return fail(error, QStringLiteral("参数 %1 必须为范围内的整数。").arg(key));
        candidate.insert(key, QString::number(value.toInteger()));
    }
    if (!validate(candidate, error)) return false;
    *fields = candidate;
    return true;
}

bool matches(const WriteStep &step, const JointProtocol::Fields &actual, QString *error)
{
    if (error) error->clear();
    if (step.expected.isEmpty()) return fail(error, QStringLiteral("缺少参数回读校验项。"));
    for (auto it = step.expected.cbegin(); it != step.expected.cend(); ++it) {
        qint64 expectedValue = 0, actualValue = 0;
        if (!integer(it.value(), &expectedValue) || !integer(actual.value(it.key()), &actualValue))
            return fail(error, QStringLiteral("参数回读缺少有效的 %1。").arg(it.key()));
        if (expectedValue != actualValue)
            return fail(error, QStringLiteral("参数回读不一致：%1，期望 %2，实际 %3。")
                        .arg(it.key(), it.value(), actual.value(it.key())));
    }
    return true;
}
}
