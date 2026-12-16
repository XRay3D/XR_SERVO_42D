// Настройщик привода XR_SERVO_42D (открытая прошивка для MKS SERVO42D_485): параметры, тестовый ход,
// калибровка и Tune, осциллограф — по Modbus RTU через адаптер RS485.
//
//   xr_servo_42d_gui [-p ПОРТ] [-b СКОРОСТЬ] [-a АДРЕС] [-c]
#include "main_window.hpp"
#include <QApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QTabWidget>
#include <QTimer>

using namespace Qt::StringLiterals;

int main(int argc, char **argv)
{
    QApplication app(argc, argv);
    QApplication::setOrganizationName(u"XR_SERVO_42D"_s);
    QApplication::setApplicationName(u"xr_servo_42d_gui"_s);
    QApplication::setApplicationVersion(QString::fromLatin1(APP_VERSION));

    QCommandLineParser cli;
    cli.setApplicationDescription(u"Настройка привода XR_SERVO_42D по Modbus RTU"_s);
    cli.addHelpOption();
    cli.addVersionOption();
    const QCommandLineOption port({ u"p"_s, u"port"_s }, u"Последовательный порт"_s, u"порт"_s);
    const QCommandLineOption baud({ u"b"_s, u"baud"_s }, u"Скорость обмена"_s, u"бод"_s);
    const QCommandLineOption addr({ u"a"_s, u"addr"_s }, u"Адрес устройства"_s, u"адрес"_s);
    const QCommandLineOption now({ u"c"_s, u"connect"_s }, u"Сразу подключиться"_s);
    // Снимки окна для документации и проверки: через 4 с снять каждую вкладку в PNG и выйти.
    QCommandLineOption grab(u"grab"_s, u"Снять вкладки в PNG в каталог и выйти"_s, u"каталог"_s);
    grab.setFlags(QCommandLineOption::HiddenFromHelp);
    cli.addOptions({ port, baud, addr, now, grab });
    cli.process(app);

    MainWindow w;
    w.show();
    w.preset(cli.value(port), cli.value(baud).toInt(), cli.value(addr).toInt(), cli.isSet(now));
    if (cli.isSet(grab)) {
        const QString dir = cli.value(grab);
        QDir().mkpath(dir);
        QTimer::singleShot(4000, &w, [&w, dir] {
            auto *tabs = w.findChild<QTabWidget *>();
            for (int i = 0; tabs && i < tabs->count(); i++) {
                tabs->setCurrentIndex(i);
                QApplication::processEvents();
                w.grab().save(u"%1/tab%2.png"_s.arg(dir).arg(i));
            }
            w.close();
        });
    }
    return QApplication::exec();
}
