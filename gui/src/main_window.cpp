#include "main_window.hpp"
#include "calib_page.hpp"
#include "fit_page.hpp"
#include "help_window.hpp"
#include "motion_page.hpp"
#include "params_page.hpp"
#include "scope_page.hpp"
#include "status_panel.hpp"
#include <QApplication>
#include <QCloseEvent>
#include <QComboBox>
#include <QDateTime>
#include <QDir>
#include <QDockWidget>
#include <QEventLoop>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QLabel>
#include <QMenuBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProgressDialog>
#include <QPushButton>
#include <QScrollArea>
#include <QSerialPortInfo>
#include <QSettings>
#include <QShortcut>
#include <QSpinBox>
#include <QStatusBar>
#include <QTabWidget>
#include <QTimer>
#include <QToolBar>

using namespace Qt::StringLiterals;

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent), dev_(new Device(this))
{
    setWindowTitle(tr("XR_SERVO_42D — настройка привода"));

    auto *tabs = new QTabWidget(this);
    params_ = new ParamsPage(dev_, tabs);
    tabs->addTab(params_, tr("Параметры"));
    tabs->addTab(new MotionPage(dev_, tabs), tr("Движение"));
    tabs->addTab(new ScopePage(dev_, tabs), tr("Осциллограф"));
    tabs->addTab(new FitPage(dev_, tabs), tr("Подбор"));
    tabs->addTab(new CalibPage(dev_, tabs), tr("Калибровка и Tune"));
    setCentralWidget(tabs);

    auto *status_dock = new QDockWidget(tr("Состояние"), this);
    status_dock->setObjectName(u"status"_s);
    auto *scroll = new QScrollArea(status_dock);
    scroll->setWidget(new StatusPanel(dev_, scroll));
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setMinimumWidth(290);
    status_dock->setWidget(scroll);
    status_dock->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable);
    addDockWidget(Qt::LeftDockWidgetArea, status_dock);

    auto *log_dock = new QDockWidget(tr("Журнал"), this);
    log_dock->setObjectName(u"log"_s);
    log_ = new QPlainTextEdit(log_dock);
    log_->setReadOnly(true);
    log_->setMaximumBlockCount(5000);
    log_->setMinimumHeight(70);
    log_dock->setWidget(log_);
    addDockWidget(Qt::BottomDockWidgetArea, log_dock);

    link_  = new QLabel(this);
    stats_ = new QLabel(this);
    statusBar()->addWidget(link_);
    statusBar()->addPermanentWidget(stats_);

    build_connection_bar();
    build_menus();

    // Esc — стоп из любого места окна (кроме открытого редактора, где Esc отменяет правку).
    auto *esc = new QShortcut(QKeySequence(Qt::Key_Escape), this);
    esc->setContext(Qt::WindowShortcut);
    connect(esc, &QShortcut::activated, this, [this] {
        if (dev_->link() == Device::Link::online)
            dev_->command(app::cmd_stop);
    });

    connect(dev_, &Device::link_changed, this, &MainWindow::on_link);
    connect(dev_, &Device::message, this, &MainWindow::log);
    connect(dev_, &Device::stats, this, [this](unsigned ok, unsigned failed) {
        stats_->setText(tr("обменов %1, ошибок %2").arg(ok).arg(failed));
    });
    on_link(Device::Link::closed);

    QSettings st;
    restoreGeometry(st.value(u"window/geometry"_s).toByteArray());
    restoreState(st.value(u"window/state"_s).toByteArray());
    if (!st.contains(u"window/geometry"_s))
        resize(1280, 820);
}

void MainWindow::build_connection_bar()
{
    auto *bar = addToolBar(tr("Подключение"));
    bar->setObjectName(u"connection"_s);
    bar->setMovable(false);

    bar->addWidget(new QLabel(tr(" Порт "), bar));
    port_ = new QComboBox(bar);
    port_->setEditable(true);
    port_->setMinimumContentsLength(22);
    port_->setToolTip(tr("Адаптер RS485. Можно вписать путь вручную (например, псевдотерминал модели sim_pty)."));
    bar->addWidget(port_);
    auto *rescan = new QPushButton(tr("↻"), bar);
    rescan->setToolTip(tr("Обновить список портов"));
    rescan->setFixedWidth(rescan->fontMetrics().horizontalAdvance(u"↻"_s) + 20);
    connect(rescan, &QPushButton::clicked, this, &MainWindow::refresh_ports);
    bar->addWidget(rescan);

    bar->addWidget(new QLabel(tr("  Скорость "), bar));
    baud_ = new QComboBox(bar);
    const ParamDesc &bd = fw::desc(P_MB_BAUD);
    for (unsigned k = 0; k <= bd.max; k++)
        baud_->addItem(fw::qs(bd.opt_name(k)), fw::qs(bd.opt_name(k)).toInt());
    bar->addWidget(baud_);

    bar->addWidget(new QLabel(tr("  Чётность "), bar));
    parity_ = new QComboBox(bar);
    parity_->addItem(tr("нет"), QSerialPort::NoParity);
    parity_->addItem(tr("чёт"), QSerialPort::EvenParity);
    parity_->addItem(tr("нечет"), QSerialPort::OddParity);
    bar->addWidget(parity_);

    bar->addWidget(new QLabel(tr("  Адрес "), bar));
    addr_ = new QSpinBox(bar);
    addr_->setRange(1, 247);
    bar->addWidget(addr_);

    bar->addWidget(new QLabel(tr("  Опрос "), bar));
    poll_ = new QComboBox(bar);
    for (int ms : { 50, 100, 200, 500, 1000 })
        poll_->addItem(tr("%1 мс").arg(ms), ms);
    bar->addWidget(poll_);
    connect(poll_, &QComboBox::currentIndexChanged, this,
            [this] { dev_->set_poll_interval(poll_->currentData().toInt()); });

    bar->addWidget(new QLabel(u"  "_s, bar));
    connect_ = new QPushButton(tr("Подключить"), bar);
    connect_->setMinimumWidth(120);
    connect(connect_, &QPushButton::clicked, this, &MainWindow::toggle_connection);
    bar->addWidget(connect_);

    refresh_ports();
    QSettings st;
    port_->setCurrentText(st.value(u"link/port"_s, port_->currentText()).toString());
    baud_->setCurrentIndex(std::max(0, baud_->findData(st.value(u"link/baud"_s, 115200).toInt())));
    parity_->setCurrentIndex(std::max(0, parity_->findData(st.value(u"link/parity"_s, QSerialPort::NoParity).toInt())));
    addr_->setValue(st.value(u"link/addr"_s, 1).toInt());
    poll_->setCurrentIndex(std::max(0, poll_->findData(st.value(u"link/poll"_s, 100).toInt())));
    dev_->set_poll_interval(poll_->currentData().toInt());
}

void MainWindow::build_menus()
{
    auto *file = menuBar()->addMenu(tr("&Файл"));
    file->addAction(tr("Сохранить параметры в файл…"), params_, &ParamsPage::export_file);
    file->addAction(tr("Загрузить параметры из файла…"), params_, &ParamsPage::import_file);
    file->addSeparator();
    file->addAction(tr("Выход"), QKeySequence::Quit, this, &QWidget::close);

    auto *drive = menuBar()->addMenu(tr("&Привод"));
    drive->addAction(tr("Перечитать параметры"), QKeySequence::Refresh, dev_, &Device::reload_params);
    drive->addAction(tr("Сохранить во flash"), QKeySequence::Save, params_, &ParamsPage::save_flash);
    drive->addAction(tr("Значения по умолчанию…"), params_, &ParamsPage::load_defaults);
    drive->addSeparator();
    drive->addAction(tr("Сбросить аварию"), this, [this] { dev_->command(app::cmd_clear_fault); });
    drive->addAction(tr("Стоп"), this, [this] { dev_->command(app::cmd_stop); });
    drive->addSeparator();
    drive->addAction(tr("Перезапустить прошивку…"), this, [this] { service_command(app::cmd_reboot); });
    drive->addAction(tr("Включить SWD…"), this, [this] { service_command(app::cmd_service); });
    for (auto *a : drive->actions())
        connect(dev_, &Device::link_changed, a, [a](Device::Link l) { a->setEnabled(l == Device::Link::online); });
    for (auto *a : drive->actions())
        a->setEnabled(false);
    // Обновление доступно и без связи: привод с негодной прошивкой отвечает загрузчиком после
    // включения питания.
    drive->addSeparator();
    auto *upd = drive->addAction(tr("Обновить прошивку…"), this, &MainWindow::update_firmware);
    upd->setEnabled(false);
    connect(dev_, &Device::link_changed, upd, [upd](Device::Link l) { upd->setEnabled(l != Device::Link::closed); });

    auto *help = menuBar()->addMenu(tr("&Справка"));
    help->addAction(QIcon::fromTheme(u"help-contents"_s), tr("Руководство"), QKeySequence::HelpContents, this,
                    [this] { HelpWindow::showHelp(this); });
    help->addSeparator();
    help->addAction(tr("О программе"), this, [this] {
        QMessageBox::about(this, tr("О программе"),
                           tr("<b>XR_SERVO_42D — настройка привода</b> %1<br>"
                              "Клиент Modbus RTU для открытой прошивки XR_SERVO_42D (плата MKS SERVO42D_485).<br>"
                              "Таблицы параметров и регистров взяты из прошивки %2.<br><br>"
                              "Qt %3")
                               .arg(QString::fromLatin1(APP_VERSION), fw::version_text(fw::VERSION),
                                    QString::fromLatin1(qVersion())));
    });
}

void MainWindow::service_command(app::Command c)
{
    const QString text =
        c == app::cmd_service
            ? tr("Включить SWD сейчас?\n\nКнопки MENU и NEXT на плате перестанут работать до выключения питания. "
                 "Мотор продолжает работать; отладчиком ядро не останавливать, пока мотор включён.")
            : tr("Перезапустить прошивку?\n\nМотор отключится, прошивка запустится заново через загрузчик. "
                 "Несохранённые параметры пропадут.");
    if (QMessageBox::question(this, command_title(c), text, QMessageBox::Yes | QMessageBox::Cancel,
                              QMessageBox::Cancel) == QMessageBox::Yes)
        dev_->command(c);
}

QString MainWindow::command_title(app::Command c)
{
    return c == app::cmd_service ? tr("SWD") : tr("Перезапуск");
}

void MainWindow::update_firmware()
{
    QSettings     st;
    const QString dir  = st.value(u"fw_dir"_s, QDir::homePath()).toString();
    const QString path = QFileDialog::getOpenFileName(this, tr("Образ прошивки"), dir,
                                                      tr("Образ прошивки (xr_servo_42d.bin *.bin)"));
    if (path.isEmpty())
        return;
    st.setValue(u"fw_dir"_s, QFileInfo(path).absolutePath());
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) {
        QMessageBox::warning(this, tr("Обновление прошивки"), tr("Не открыть %1: %2").arg(path, f.errorString()));
        return;
    }
    const QByteArray img = f.readAll();
    if (const QString why = fw::check_image(std::span(reinterpret_cast<const uint8_t *>(img.constData()),
                                                      static_cast<size_t>(img.size())));
        !why.isEmpty()) {
        QMessageBox::warning(this, tr("Обновление прошивки"), tr("%1:\n%2").arg(QFileInfo(path).fileName(), why));
        return;
    }
    QString now;
    if (dev_->in_bootloader())
        now = tr("Привод сейчас в загрузчике.");
    else if (dev_->link() == Device::Link::online)
        now = tr("Сейчас работает прошивка %1; мотор отключится.").arg(fw::version_text(dev_->telemetry().fw_version));
    else
        now = tr("Привод не отвечает: после подтверждения выключите и включите его питание.");
    if (QMessageBox::question(this, tr("Обновление прошивки"),
                              tr("Записать %1 (%2 байт)?\n\n%3\nПараметры и калибровка во flash сохраняются. "
                                 "Если запись прервётся, привод останется в загрузчике — запись можно повторить.")
                                  .arg(QFileInfo(path).fileName())
                                  .arg(img.size())
                                  .arg(now),
                              QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Yes)
        return;

    auto *dlg = new QProgressDialog(tr("Подготовка…"), tr("Отменить"), 0, 100, this);
    dlg->setWindowTitle(tr("Обновление прошивки"));
    dlg->setWindowModality(Qt::WindowModal);
    dlg->setMinimumDuration(0);
    dlg->setAutoClose(false);
    dlg->setAutoReset(false);
    dlg->setAttribute(Qt::WA_DeleteOnClose);
    connect(dlg, &QProgressDialog::canceled, dev_, &Device::update_cancel);
    connect(dev_, &Device::update_progress, dlg, [dlg](int pct, const QString &stage) {
        dlg->setLabelText(stage);
        dlg->setValue(pct);
    });
    connect(dev_, &Device::update_finished, dlg, [this, dlg](bool ok, const QString &text) {
        dlg->close();
        if (ok)
            QMessageBox::information(this, tr("Обновление прошивки"), tr("Готово: работает прошивка %1.").arg(text));
        else
            QMessageBox::warning(this, tr("Обновление прошивки"), tr("Не удалось: %1.").arg(text));
    });
    dlg->show();
    dev_->update_firmware(img);
}

void MainWindow::refresh_ports()
{
    const QString cur = port_->currentText();
    port_->clear();
    for (const auto &info : QSerialPortInfo::availablePorts()) {
        QString label = info.systemLocation();
        if (!info.description().isEmpty())
            label += u" — "_s + info.description();
        port_->addItem(label, info.systemLocation());
    }
    if (!cur.isEmpty())
        port_->setCurrentText(cur);
}

void MainWindow::preset(const QString &port, int baud, int addr, bool connect_now)
{
    if (!port.isEmpty())
        port_->setCurrentText(port);
    if (baud > 0)
        if (int i = baud_->findData(baud); i >= 0)
            baud_->setCurrentIndex(i);
    if (addr > 0)
        addr_->setValue(addr);
    if (connect_now)
        toggle_connection();
}

void MainWindow::toggle_connection()
{
    if (dev_->link() != Device::Link::closed) {
        dev_->close();
        return;
    }
    // В списке «/dev/ttyUSB0 — описание»; вписанный вручную путь берём как есть.
    QString port = port_->currentText().section(u" — "_s, 0, 0).trimmed();
    if (port.isEmpty()) {
        QMessageBox::warning(this, tr("Подключение"), tr("Не выбран порт."));
        return;
    }
    ModbusRtu::Settings s;
    s.port   = port;
    s.baud   = baud_->currentData().toInt();
    s.parity = static_cast<QSerialPort::Parity>(parity_->currentData().toInt());
    s.addr   = static_cast<uint8_t>(addr_->value());
    if (auto r = dev_->open(s); !r) {
        log(Device::Level::error, tr("Не удалось открыть %1: %2").arg(port, r.error()));
        QMessageBox::warning(this, tr("Подключение"), tr("Не удалось открыть %1:\n%2").arg(port, r.error()));
        return;
    }
    QSettings st;
    st.setValue(u"link/port"_s, port);
    st.setValue(u"link/baud"_s, s.baud);
    st.setValue(u"link/parity"_s, static_cast<int>(s.parity));
    st.setValue(u"link/addr"_s, s.addr);
    st.setValue(u"link/poll"_s, poll_->currentData().toInt());
}

void MainWindow::on_link(Device::Link l)
{
    const bool closed = l == Device::Link::closed;
    for (QWidget *w : std::initializer_list<QWidget *>{ port_, baud_, parity_, addr_ })
        w->setEnabled(closed);
    connect_->setText(closed ? tr("Подключить") : tr("Отключить"));
    QString text, color;
    switch (l) {
    case Device::Link::closed:     text = tr("Не подключено"); color = u"#7f8790"_s; break;
    case Device::Link::connecting: text = tr("Подключение…"); color = u"#c78a00"_s; break;
    case Device::Link::online:     text = tr("На связи: %1, адрес %2").arg(dev_->settings().port).arg(dev_->settings().addr);
                                   color = u"#2e9d4f"_s; break;
    case Device::Link::lost:       text = tr("Нет ответа от привода"); color = u"#c0392b"_s; break;
    }
    link_->setText(u"<span style='color:%1'>●</span> %2"_s.arg(color, text.toHtmlEscaped()));
    if (closed)
        stats_->clear();
}

void MainWindow::log(Device::Level level, const QString &text)
{
    const QString color = level == Device::Level::error ? u"#c0392b"_s
                        : level == Device::Level::warn  ? u"#b07800"_s
                                                        : QString();
    QString line = u"<span style='color:gray'>%1</span>&nbsp;&nbsp;"_s.arg(QTime::currentTime().toString(u"HH:mm:ss.zzz"_s));
    line += color.isEmpty() ? text.toHtmlEscaped() : u"<span style='color:%1'>%2</span>"_s.arg(color, text.toHtmlEscaped());
    log_->appendHtml(line);
    if (level == Device::Level::error)
        statusBar()->showMessage(text, 8000);
}

void MainWindow::closeEvent(QCloseEvent *e)
{
    if (dev_->link() == Device::Link::online && dev_->has_telemetry() && dev_->telemetry().has(regs::ST_TEST)) {
        const auto r = QMessageBox::question(this, tr("Выход"), tr("Идёт тестовый ход. Остановить его и выйти?"),
                                             QMessageBox::Yes | QMessageBox::Cancel);
        if (r != QMessageBox::Yes) {
            e->ignore();
            return;
        }
        // Дать команде «стоп» уйти до закрытия порта.
        QEventLoop loop;
        connect(dev_, &Device::command_finished, &loop, &QEventLoop::quit);
        QTimer::singleShot(500, &loop, &QEventLoop::quit);
        dev_->command(app::cmd_stop);
        loop.exec();
    }
    QSettings st;
    st.setValue(u"window/geometry"_s, saveGeometry());
    st.setValue(u"window/state"_s, saveState());
    dev_->close();
    e->accept();
}
