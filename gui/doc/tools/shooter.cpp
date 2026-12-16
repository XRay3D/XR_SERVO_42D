// LD_PRELOAD-библиотека: снимает окна и меню настройщика XR_SERVO_42D для руководства
// (gui/doc/images). Запускается из make-screenshots.sh; код программы не меняется.
// Программа подключена к виртуальной плате sim_pty; шаги идут по таймеру: вкладки с ходом,
// осциллограммой и подбором, меню, окно справки; затем процесс завершается.
// Окружение: SHOT_OUT — каталог снимков. Сделано по образцу KT_XXX/doc/tools/shooter.cpp.
#include <QAbstractButton>
#include <QApplication>
#include <QComboBox>
#include <QLineEdit>
#include <QListWidget>
#include <QMainWindow>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPainter>
#include <QPushButton>
#include <QSpinBox>
#include <QStyleHints>
#include <QTabWidget>
#include <QTextBrowser>
#include <QTimer>
#include <cstdio>
#include <functional>
#include <unistd.h>

using namespace Qt::StringLiterals;

static QString outDir() { return qEnvironmentVariable("SHOT_OUT"); }
static QMainWindow* mw() {
    for(auto w: QApplication::topLevelWidgets())
        if(auto m = qobject_cast<QMainWindow*>(w); m && !m->parentWidget() && m->objectName() != u"HelpWindow"_s) return m;
    return nullptr;
}
static QMainWindow* helpWindow() {
    for(auto w: QApplication::topLevelWidgets())
        if(w->objectName() == u"HelpWindow"_s && w->isVisible()) return static_cast<QMainWindow*>(w);
    return nullptr;
}
static QTabWidget* tabs() { return mw()->findChild<QTabWidget*>(); }
static void save(const QString& name, QWidget* base, QList<QWidget*> overlays = {}) {
    QPixmap pix = base->grab();
    QPainter p{&pix};
    const QPoint origin = base->mapToGlobal(QPoint{});
    QRect crop;
    for(auto w: overlays) {
        const QRect r{w->mapToGlobal(QPoint{}) - origin, w->size()};
        p.drawPixmap(r.topLeft(), w->grab());
        crop = crop.united(r);
    }
    p.end();
    if(!overlays.isEmpty()) { // меню: только его область с полосой меню и полем справа/снизу
        const qreal dpr = pix.devicePixelRatio();
        const QRect logical = QRect{QPoint{0, 0}, crop.bottomRight() + QPoint{60, 30}};
        pix = pix.copy(QRect{QPoint{0, 0}, logical.size() * dpr}.intersected(QRect{QPoint{}, pix.size()}));
        pix.setDevicePixelRatio(dpr);
    }
    pix.save(outDir() + u'/' + name + u".png"_s);
    fprintf(stderr, "SHOT %s %dx%d\n", qPrintable(name), pix.width(), pix.height());
}
static QMenu* topMenu(const QString& title) {
    for(auto a: mw()->menuBar()->actions())
        if(a->text().remove(u'&') == title) return a->menu();
    return nullptr;
}
static void popupTop(const QString& title) {
    auto bar = mw()->menuBar();
    for(auto a: bar->actions())
        if(a->text().remove(u'&') == title) {
            bar->setActiveAction(a);
            a->menu()->popup(bar->mapToGlobal(bar->actionGeometry(a).bottomLeft()));
        }
}
static QAction* findAction(QMenu* m, const QString& text) {
    for(auto a: m->actions())
        if(a->text().remove(u'&').startsWith(text)) return a;
    return nullptr;
}
static void closeMenus() {
    for(auto w: QApplication::topLevelWidgets())
        if(auto m = qobject_cast<QMenu*>(w); m && m->isVisible()) m->hide();
}
// Кнопка по началу надписи на текущей вкладке (или во всём окне).
static QPushButton* button(const QString& text, QWidget* in = nullptr) {
    for(auto b: (in ? in : mw())->findChildren<QPushButton*>())
        if(b->isVisible() && b->text().startsWith(text)) return b;
    fprintf(stderr, "SHOT no button %s\n", qPrintable(text));
    return nullptr;
}
static void click(const QString& text, QWidget* in = nullptr) {
    if(auto b = button(text, in)) QMetaObject::invokeMethod(b, &QAbstractButton::click, Qt::QueuedConnection);
}

// Шаг возвращает true, когда можно переходить к следующему (ожидание — false).
static std::vector<std::function<bool()>> steps;
static size_t stepIndex{};
static int waited{};
static int msgCount{};
static bool acceptBoxes{}; // подтверждать «Да» (запуск подбора), а не закрывать

static bool wait(int ticks) { return ++waited >= ticks ? (waited = 0, true) : false; }

static void runSteps() {
    auto timer = new QTimer{qApp};
    timer->setInterval(500);
    QObject::connect(timer, &QTimer::timeout, [] {
        if(auto box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
            if(acceptBoxes && box->button(QMessageBox::Yes)) {
                box->button(QMessageBox::Yes)->click();
                return;
            }
            save(u"msg_%1"_s.arg(++msgCount), box);
            fprintf(stderr, "SHOT message: %s\n", qPrintable(box->text()));
            box->reject();
            return;
        }
        if(stepIndex >= steps.size()) { fflush(stderr); _exit(0); }
        if(steps[stepIndex]()) { stepIndex++; waited = 0; }
    });
    timer->start();
}

static void setup() {
    QGuiApplication::styleHints()->setColorScheme(Qt::ColorScheme::Light);
    steps = {
        [] { mw()->resize(1400, 900); mw()->move(20, 20); return true; },
        [] { return wait(8); }, // подключение и первое чтение параметров
        [] { tabs()->setCurrentIndex(0); return true; },
        [] { save(u"01-parametry"_s, mw()); return true; },
        // Движение: ходы туда-обратно, тренды за несколько секунд
        [] { tabs()->setCurrentIndex(1); click(u"Ходы туда-обратно"_s, tabs()->currentWidget()); return true; },
        [] { return wait(14); },
        [] { save(u"02-dvizhenie"_s, mw()); return true; },
        // Осциллограф: запись сразу, пока ходы идут
        [] {
            tabs()->setCurrentIndex(2);
            auto page = tabs()->currentWidget();
            page->findChild<QSpinBox*>()->setValue(4);
            click(u"Записать"_s, page);
            return true;
        },
        [] { return wait(6); },
        [] { save(u"03-oscillograf"_s, mw()); return true; },
        [] { tabs()->setCurrentIndex(1); click(u"Стоп"_s, tabs()->currentWidget()); return true; },
        [] { return wait(6); },
        // Подбор: запуск с подтверждением, ждём «Применить»
        [] { tabs()->setCurrentIndex(3); acceptBoxes = true; click(u"Подобрать"_s, tabs()->currentWidget()); return true; },
        [] {
            auto b = button(u"Применить"_s, tabs()->currentWidget());
            return (b && b->isEnabled()) || wait(160);
        },
        [] { acceptBoxes = false; return wait(2); },
        [] { save(u"04-podbor"_s, mw()); return true; },
        [] { tabs()->setCurrentIndex(4); return wait(2); },
        [] { save(u"05-kalibrovka"_s, mw()); return true; },
        // Меню
        [] { tabs()->setCurrentIndex(0); popupTop(u"Файл"_s); return true; },
        [] { save(u"10-menu-fail"_s, mw(), {topMenu(u"Файл"_s)}); closeMenus(); return true; },
        [] { popupTop(u"Привод"_s); return true; },
        [] { save(u"11-menu-privod"_s, mw(), {topMenu(u"Привод"_s)}); closeMenus(); return true; },
        // Окно справки на разделе о подборе
        [] {
            auto a = findAction(topMenu(u"Справка"_s), u"Руководство"_s);
            QMetaObject::invokeMethod(a, &QAction::trigger, Qt::QueuedConnection);
            return true;
        },
        [] {
            auto help = helpWindow();
            if(!help) return wait(10);
            help->resize(1150, 760);
            auto browser = help->findChild<QTextBrowser*>();
            QUrl url = browser->source();
            url.setFragment(u"вкладка-подбор"_s);
            browser->setSource(url);
            return true;
        },
        [] { return wait(2); },
        [] { if(auto h = helpWindow()) save(u"20-spravka"_s, h); return true; },
    };
    QTimer::singleShot(1500, qApp, runSteps);
}
Q_COREAPP_STARTUP_FUNCTION(setup)
