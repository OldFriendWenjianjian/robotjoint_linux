#include "parameterprofile.h"
#include <QJsonDocument>
#include <QJsonObject>
#include <QtTest>

namespace {
JointProtocol::Fields good()
{
    return {{"MTYPE", "3"}, {"SKP", "2500"}, {"SKI", "5000"}, {"PPK", "40"},
            {"SWIN", "20"}, {"ICC", "800"}, {"ICP", "1200"}, {"IPT", "200"},
            {"IRT", "2000"}, {"IRATE", "5000"}, {"IFRATE", "5000"},
            {"PVEL", "200"}, {"PERF", "0"}, {"VLIM", "900"}, {"SMOD", "80"},
            {"PLIM", "1"}, {"PMIN", "-16384"}, {"PMAX", "32768"}};
}

QByteArray changeJson(const QString &key, const QJsonValue &value)
{
    auto root = QJsonDocument::fromJson(JointParameters::toJson(good(), "device-123")).object();
    auto parameters = root.value("parameters").toObject();
    parameters.insert(key, value);
    root.insert("parameters", parameters);
    return QJsonDocument(root).toJson();
}
}

class ParameterProfileTest final : public QObject
{
    Q_OBJECT
private slots:
    void roundtrip()
    {
        auto input = good();
        input.insert("EN", "1"); input.insert("E0", "1234"); input.insert("NODE", "2");
        const auto json = JointParameters::toJson(input, "00320024463050172038394D");
        QVERIFY(!json.isEmpty());
        JointProtocol::Fields output;
        QString error;
        QVERIFY2(JointParameters::fromJson(json, &output, &error), qPrintable(error));
        QCOMPARE(output, good());
        QVERIFY(!json.contains("\"EN\""));
        QVERIFY(!json.contains("\"NODE\""));
        QVERIFY(!json.contains("\"E0\""));
        QVERIFY(!JointParameters::writableKeys().contains("MTYPE"));
    }

    void currentGoesToTheMotorCeiling()
    {
        // 86 series (MTYPE 3/4) up to 21 A, 100 series (MTYPE 1/2) up to 40 A.
        QString error;
        auto fields = good(); fields["ICC"] = "21000"; fields["ICP"] = "21000";
        QVERIFY2(!JointParameters::toJson(fields, "device").isEmpty(), "86 series at 21 A");
        fields["MTYPE"] = "1"; fields["ICC"] = "30000"; fields["ICP"] = "40000";
        const auto json = JointParameters::toJson(fields, "device");
        JointProtocol::Fields output;
        QVERIFY2(JointParameters::fromJson(json, &output, &error), qPrintable(error));
        QCOMPARE(output.value("ICP"), QString("40000"));
        QCOMPARE(JointProtocol::motorCurrentLimit(2), qint64(40000));
        QCOMPARE(JointProtocol::motorCurrentLimit(4), qint64(21000));
    }

    void rejectsInvalidJson_data()
    {
        QTest::addColumn<QByteArray>("json");
        const auto valid = JointParameters::toJson(good(), "device");
        QTest::newRow("malformed") << QByteArray("{");
        QTest::newRow("not-object") << QByteArray("[]");
        QTest::newRow("original-format") << QByteArray("{\"name\":\"ZE300\",\"poles\":13}");
        QTest::newRow("wrong-version") << QByteArray(valid).replace("\"version\": 1", "\"version\": 2");
        QTest::newRow("oversize") << (valid + QByteArray(65536, ' '));
        QTest::newRow("decimal") << changeJson("PVEL", 200.5);
        QTest::newRow("numeric-string") << changeJson("PVEL", "200");
        QTest::newRow("boolean") << changeJson("PERF", true);
        QTest::newRow("unknown-command") << changeJson("SPEED", 100);
        QTest::newRow("forbidden-calibration") << changeJson("E0", 123);
        QTest::newRow("forbidden-address") << changeJson("NODE", 3);
        QTest::newRow("integral-decimal") << QByteArray(valid).replace("\"PVEL\": 200", "\"PVEL\": 200.0");
        QTest::newRow("exponent") << QByteArray(valid).replace("\"PVEL\": 200", "\"PVEL\": 2e2");
        QTest::newRow("negative-zero") << QByteArray(valid).replace("\"PERF\": 0", "\"PERF\": -0");
        auto root = QJsonDocument::fromJson(valid).object();
        auto parameters = root["parameters"].toObject();
        parameters.remove("SMOD"); root["parameters"] = parameters;
        QTest::newRow("missing-parameter") << QJsonDocument(root).toJson();
    }

    void rejectsInvalidJson()
    {
        QFETCH(QByteArray, json);
        JointProtocol::Fields output{{"unchanged", "1"}};
        QString error;
        QVERIFY(!JointParameters::fromJson(json, &output, &error));
        QVERIFY(!error.isEmpty());
        QCOMPARE(output, (JointProtocol::Fields{{"unchanged", "1"}}));
    }

    void rejectsUnsafeValues_data()
    {
        QTest::addColumn<QString>("key"); QTest::addColumn<QString>("value");
        QTest::newRow("missing-model") << QString("MTYPE") << QString();
        QTest::newRow("unknown-model") << QString("MTYPE") << QString("5");
        QTest::newRow("noncanonical") << QString("ICC") << QString("0800");
        QTest::newRow("newline") << QString("ICC") << QString("800\nSTOP");
        QTest::newRow("overflow") << QString("PMAX") << QString("9223372036854775808");
        QTest::newRow("invalid-window") << QString("SWIN") << QString("30");
        QTest::newRow("inverted-current") << QString("ICP") << QString("700");
        QTest::newRow("invalid-slope") << QString("IRATE") << QString("501");
        QTest::newRow("inverted-limits") << QString("PMIN") << QString("32768");
        QTest::newRow("speed-mode-limit") << QString("PVEL") << QString("2501");
        QTest::newRow("voltage-mode-limit") << QString("VLIM") << QString("1001");
        QTest::newRow("negative-current") << QString("ICC") << QString("-1");
        QTest::newRow("above-86-series-ceiling") << QString("ICP") << QString("21001");
    }

    void rejectsUnsafeValues()
    {
        QFETCH(QString, key); QFETCH(QString, value);
        auto fields = good();
        if (value.isNull()) fields.remove(key); else fields[key] = value;
        QString error;
        QVERIFY(!JointParameters::validate(fields, &error));
        QVERIFY(!error.isEmpty());
        QVERIFY(JointParameters::writePlan(fields).isEmpty());
        QVERIFY(JointParameters::toJson(fields, "uid").isEmpty());
    }

    void modelSpecificLimits()
    {
        auto fields = good();
        fields["PERF"] = "1"; fields["PVEL"] = "3570"; fields["VLIM"] = "1154";
        QVERIFY(JointParameters::validate(fields));
        fields["VLIM"] = "1155";
        QVERIFY(!JointParameters::validate(fields));
        fields["MTYPE"] = "1"; fields["VLIM"] = "1350";
        QVERIFY(!JointParameters::validate(fields));
        fields["PVEL"] = "3020";
        QVERIFY(JointParameters::validate(fields));
    }

    void orderedPlanAndReadback()
    {
        const auto plan = JointParameters::writePlan(good());
        QCOMPARE(plan.size(), 7);
        QCOMPARE(plan.front().command, QByteArray("PERF 0"));
        QCOMPARE(plan[3].command, QByteArray("PVEL 200"));
        QCOMPARE(plan[4].command, QByteArray("VLIM 900"));
        QCOMPARE(plan.back().command, QByteArray("LIMIT -16384 32768"));
        for (const auto &step : plan) {
            QVERIFY(JointParameters::matches(step, good()));
            QVERIFY(!step.command.startsWith("MOTOR"));
            QVERIFY(step.command.size() <= JointProtocol::MaxCommand);
        }
        auto readback = good(); readback["VLIM"] = "1000";
        QString error;
        QVERIFY(!JointParameters::matches(plan[4], readback, &error));
        QVERIFY(error.contains("VLIM"));
        readback = good(); readback["MTYPE"] = "4";
        QVERIFY(!JointParameters::matches(plan.front(), readback));
        readback = good(); readback.remove("PVEL");
        QVERIFY(!JointParameters::matches(plan[3], readback));
    }

    void disabledLimitsOnlyCheckEnableFlag()
    {
        auto fields = good(); fields["PLIM"] = "0";
        const auto plan = JointParameters::writePlan(fields);
        QCOMPARE(plan.last().command, QByteArray("LIMIT OFF"));
        auto readback = fields;
        readback["PMIN"] = "-1000000000"; readback["PMAX"] = "1000000000";
        QVERIFY(JointParameters::matches(plan.last(), readback));
        readback["PLIM"] = "1";
        QVERIFY(!JointParameters::matches(plan.last(), readback));
    }
};

QTEST_GUILESS_MAIN(ParameterProfileTest)
#include "tst_parameterprofile.moc"
