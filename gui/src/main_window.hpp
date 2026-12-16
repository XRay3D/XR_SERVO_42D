// Главное окно: подключение, вкладки, сводка состояния, журнал.
#pragma once
#include "device.hpp"
#include <QMainWindow>

class QComboBox;
class QLabel;
class QPlainTextEdit;
class QPushButton;
class QSpinBox;
class ParamsPage;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);

    // Подставить настройки подключения (из командной строки) и, если нужно, подключиться.
    void preset(const QString &port, int baud, int addr, bool connect_now);

protected:
    void closeEvent(QCloseEvent *e) override;

private:
    void build_connection_bar();
    void build_menus();
    void refresh_ports();
    void toggle_connection();
    void on_link(Device::Link l);
    void log(Device::Level level, const QString &text);
    void service_command(app::Command c);
    static QString command_title(app::Command c);
    void update_firmware();

    Device         *dev_;
    ParamsPage     *params_ = nullptr;
    QComboBox      *port_ = nullptr, *baud_ = nullptr, *parity_ = nullptr, *poll_ = nullptr;
    QSpinBox       *addr_ = nullptr;
    QPushButton    *connect_ = nullptr;
    QPlainTextEdit *log_ = nullptr;
    QLabel         *link_ = nullptr, *stats_ = nullptr;
};
