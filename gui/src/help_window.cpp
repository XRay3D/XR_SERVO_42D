#include "help_window.hpp"
#include <QtWidgets>

using namespace Qt::Literals;

// Руководство встроено в ресурсы: gui/CMakeLists.txt, qt_add_resources(... "doc")
static constexpr auto HELP_SOURCE = "qrc:/doc/README.md";
static constexpr auto HELP_SETTINGS_GROUP = "HelpWindow";
// Снимки окон в gui/doc/images сняты с масштабом 2 (gui/doc/tools/make-screenshots.sh)
static constexpr qreal HELP_IMAGE_SCALE = 2.0;
// Значки кнопок в тексте руководства (<img … width="16" height="16">)
static constexpr int HELP_ICON_SIZE = 16;

class HelpBrowser final : public QTextBrowser {
public:
    using QTextBrowser::QTextBrowser;
    std::function<void()> resized;

    QString localPath(const QUrl& name) const {
        // относительные имена — от каталога документа (source() во время загрузки ещё пуст)
        const QUrl url = name.isRelative() ? document()->baseUrl().resolved(name) : name;
        return url.scheme() == u"qrc"_s ? u':' + url.path() : url.toLocalFile();
    }

    QVariant loadResource(int type, const QUrl& name) override {
        if(type == QTextDocument::MarkdownResource) {
            // Значки <img …> внутри текста markdown-импорт Qt не переносит: после первой
            // такой ячейки таблицы весь остальной текст пропадает. Заменяются на ![alt](src).
            QString markdown = QTextBrowser::loadResource(type, name).toString();
            static const QRegularExpression img{uR"re(<img\b[^>]*?\bsrc="([^"]+)"[^>]*>)re"_s};
            static const QRegularExpression alt{uR"re(\balt="([^"]*)")re"_s};
            for(qsizetype from{};;) {
                const auto m = img.match(markdown, from);
                if(!m.hasMatch()) break;
                const QString text = alt.match(m.captured()).captured(1);
                const QString image = u"![%1](%2)"_s.arg(text, m.captured(1));
                markdown.replace(m.capturedStart(), m.capturedLength(), image);
                from = m.capturedStart() + image.size();
            }
            return markdown;
        }
        if(type != QTextDocument::ImageResource)
            return QTextBrowser::loadResource(type, name);
        const QString path = localPath(name);
        if(path.endsWith(u".svg"_s)) {
            // Значок кнопки берётся из текущей темы (светлой или тёмной), файл — запасной вариант
            QIcon icon = QIcon::fromTheme(QFileInfo{path}.completeBaseName());
            if(icon.isNull()) icon = QIcon{path};
            return icon.pixmap(QSize{HELP_ICON_SIZE, HELP_ICON_SIZE}, devicePixelRatioF());
        }
        QImage image{path};
        image.setDevicePixelRatio(HELP_IMAGE_SCALE);
        return image;
    }

protected:
    void resizeEvent(QResizeEvent* event) override {
        QTextBrowser::resizeEvent(event);
        if(resized) resized();
    }
};

QString HelpWindow::headingAnchor(const QString& title) {
    QString anchor;
    for(const QChar c: title.toLower())
        if(c.isLetterOrNumber() || c == u'-' || c == u'_') anchor += c;
        else if(c == u' ') anchor += u'-';
    return anchor;
}

void HelpWindow::showHelp(QWidget* parent) {
    static QPointer<HelpWindow> instance;
    if(!instance) instance = new HelpWindow{parent};
    if(instance->isMinimized()) instance->showNormal();
    else instance->show();
    instance->raise();
    instance->activateWindow();
}

HelpWindow::HelpWindow(QWidget* parent)
    : QMainWindow{parent, Qt::Window} {
    setWindowTitle(u"Руководство"_s);
    setObjectName("HelpWindow");

    ui.browser = new HelpBrowser{this};
    ui.browser->setOpenExternalLinks(true);

    ui.contents = new QTreeWidget{this};
    ui.contents->setHeaderHidden(true);

    auto searchPage = new QWidget{this};
    ui.searchEdit = new QLineEdit{searchPage};
    ui.searchEdit->setPlaceholderText(u"Искать в руководстве"_s);
    ui.searchEdit->setClearButtonEnabled(true);
    ui.searchEdit->addAction(QIcon::fromTheme(u"edit-find"_s), QLineEdit::LeadingPosition);
    ui.searchResults = new QListWidget{searchPage};
    ui.searchResults->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff); // длинные названия — с «…»
    ui.searchResults->setTextElideMode(Qt::ElideMiddle);
    auto searchLayout = new QVBoxLayout{searchPage};
    searchLayout->setContentsMargins({});
    searchLayout->addWidget(ui.searchEdit);
    searchLayout->addWidget(ui.searchResults);

    ui.sideTabs = new QTabWidget{this};
    ui.sideTabs->addTab(ui.contents, u"Содержание"_s);
    ui.sideTabs->addTab(searchPage, u"Поиск"_s);

    ui.splitter = new QSplitter{this};
    ui.splitter->addWidget(ui.sideTabs);
    ui.splitter->addWidget(ui.browser);
    ui.splitter->setStretchFactor(1, 1);
    ui.splitter->setChildrenCollapsible(false);
    setCentralWidget(ui.splitter);

    // Панель инструментов
    static constexpr auto icon = [](const QString& name) { return QIcon::fromTheme(name); };
    auto toolBar = addToolBar(u"Справка"_s);
    toolBar->setObjectName("HelpToolBar");
    toolBar->setMovable(false);
    toolBar->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);

    ui.sideAction = toolBar->addAction(u"Спрятать"_s, this, [this] { setSideVisible(!ui.sideTabs->isVisible()); });
    ui.sideAction->setToolTip(u"Спрятать или показать содержание"_s);
    auto backAction = toolBar->addAction(icon(u"go-previous"_s), u"Назад"_s, ui.browser, &QTextBrowser::backward);
    backAction->setShortcut(QKeySequence::Back);
    backAction->setEnabled(false);
    auto forwardAction = toolBar->addAction(icon(u"go-next"_s), u"Вперёд"_s, ui.browser, &QTextBrowser::forward);
    forwardAction->setShortcut(QKeySequence::Forward);
    forwardAction->setEnabled(false);
    toolBar->addAction(icon(u"go-home"_s), u"В начало"_s, ui.browser, &QTextBrowser::home);
    toolBar->addSeparator();
    toolBar->addAction(icon(u"zoom-out"_s), u"Мельче"_s, QKeySequence::ZoomOut, ui.browser, [this] { ui.browser->zoomOut(); });
    toolBar->addAction(icon(u"zoom-in"_s), u"Крупнее"_s, QKeySequence::ZoomIn, ui.browser, [this] { ui.browser->zoomIn(); });
    toolBar->addSeparator();
    toolBar->addAction(icon(u"edit-find"_s), u"Поиск"_s, QKeySequence::Find, this, [this] {
        setSideVisible(true);
        ui.sideTabs->setCurrentIndex(1);
        ui.searchEdit->setFocus();
        ui.searchEdit->selectAll();
    });
    connect(ui.browser, &QTextBrowser::backwardAvailable, backAction, &QAction::setEnabled);
    connect(ui.browser, &QTextBrowser::forwardAvailable, forwardAction, &QAction::setEnabled);

    // Переходы по содержанию и результатам поиска
    auto openHeading = [this](QTreeWidgetItem* item) {
        const auto index = item->data(0, Qt::UserRole).toULongLong();
        if(index >= headings.size()) return;
        QUrl url = ui.browser->source();
        url.setFragment(headings[index].anchor);
        ui.browser->setSource(url);
    };
    connect(ui.contents, &QTreeWidget::itemClicked, this, openHeading);
    connect(ui.contents, &QTreeWidget::itemActivated, this, openHeading);

    connect(ui.searchEdit, &QLineEdit::textChanged, this, &HelpWindow::search);
    auto openResult = [this](QListWidgetItem* item) {
        if(!item->data(Qt::UserRole).isValid()) return; // «Ничего не найдено»
        QTextCursor cursor{ui.browser->document()};
        cursor.setPosition(item->data(Qt::UserRole).toInt());
        cursor.setPosition(item->data(Qt::UserRole + 1).toInt(), QTextCursor::KeepAnchor);
        ui.browser->setTextCursor(cursor);
        ui.browser->ensureCursorVisible();
    };
    connect(ui.searchResults, &QListWidget::itemClicked, this, openResult);
    connect(ui.searchResults, &QListWidget::itemActivated, this, openResult);

    // Подсветка текущего раздела в содержании при прокрутке
    connect(ui.browser->verticalScrollBar(), &QScrollBar::valueChanged, this, &HelpWindow::syncContents);

    // Снимки подгоняются под ширину окна; при изменении размера — с задержкой
    auto fitTimer = new QTimer{this};
    fitTimer->setSingleShot(true);
    fitTimer->setInterval(150);
    connect(fitTimer, &QTimer::timeout, this, &HelpWindow::fitImages);
    ui.browser->resized = [fitTimer] { fitTimer->start(); };

    // Документ (пере)загружен: setSource при открытии, reload при смене темы
    connect(ui.browser, &QTextBrowser::sourceChanged, this, [this](const QUrl& url) {
        if(ui.browser->document()->revision() != preparedRevision) prepareDocument();
        // Сам QTextBrowser к якорю с кириллицей не прокручивает; «Назад»/«Вперёд»
        // после этого сигнала всё равно восстанавливают сохранённую позицию.
        if(url.hasFragment()) ui.browser->scrollToAnchor(url.fragment(QUrl::FullyDecoded));
        syncContents();
    });
    // Значки в тексте берутся из темы: при смене светлой/тёмной схемы перечитать
    connect(qApp->styleHints(), &QStyleHints::colorSchemeChanged, ui.browser, &QTextBrowser::reload);

    resize(1100, 750);
    ui.splitter->setSizes({280, 820});
    QSettings settings;
    settings.beginGroup(HELP_SETTINGS_GROUP);
    restoreGeometry(settings.value("geometry").toByteArray());
    ui.splitter->restoreState(settings.value("splitter").toByteArray());
    setSideVisible(settings.value("sideVisible", true).toBool());
    settings.endGroup();

    ui.browser->setSource(QUrl{QString::fromLatin1(HELP_SOURCE)});
}

HelpWindow::~HelpWindow() = default;

void HelpWindow::closeEvent(QCloseEvent* event) {
    QSettings settings;
    settings.beginGroup(HELP_SETTINGS_GROUP);
    settings.setValue("geometry", saveGeometry());
    settings.setValue("splitter", ui.splitter->saveState());
    settings.setValue("sideVisible", ui.sideTabs->isVisible());
    settings.endGroup();
    QMainWindow::closeEvent(event);
}

void HelpWindow::setSideVisible(bool visible) {
    ui.sideTabs->setVisible(visible);
    ui.sideAction->setText(visible ? u"Спрятать"_s : u"Показать"_s);
    ui.sideAction->setIcon(QIcon::fromTheme(visible ? u"sidebar-collapse-left"_s : u"sidebar-expand-left"_s));
}

// Заголовкам — якоря как на GitHub (ссылки в README.md ведут на них), дерево содержания.
void HelpWindow::prepareDocument() {
    auto doc = ui.browser->document();
    doc->setUndoRedoEnabled(false);

    headings.clear();
    ui.contents->clear();
    ui.searchResults->clear();
    ui.browser->setExtraSelections({});

    QHash<QString, int> used;
    std::array<QTreeWidgetItem*, 7> parents{}; // последний элемент дерева на каждом уровне 1…6
    QTextCursor cursor{doc};
    cursor.beginEditBlock();
    for(auto block = doc->begin(); block.isValid(); block = block.next()) {
        const int level = block.blockFormat().headingLevel();
        if(level < 1 || level >= int(parents.size())) continue;
        const QString title = block.text().trimmed();
        QString anchor = headingAnchor(title);
        if(const int n = used[anchor]++) anchor += u'-' + QString::number(n); // повторы: «-1», «-2»…

        cursor.setPosition(block.position());
        cursor.setPosition(block.position() + block.length() - 1, QTextCursor::KeepAnchor);
        QTextCharFormat format;
        format.setAnchor(true);
        format.setAnchorNames({anchor});
        cursor.mergeCharFormat(format);

        QTreeWidgetItem* item{};
        if(anchor != u"содержание"_s) { // оглавление в самом тексте дублирует дерево
            QTreeWidgetItem* parent{};
            for(int l = level - 1; l > 0 && !parent; --l) parent = parents[l];
            item = parent ? new QTreeWidgetItem{parent, {title}} : new QTreeWidgetItem{ui.contents, {title}};
            item->setData(0, Qt::UserRole, qulonglong(headings.size()));
            item->setToolTip(0, title);
            parents[level] = item;
            std::fill(parents.begin() + level + 1, parents.end(), nullptr);
        }
        headings.push_back({block.position(), title, anchor, item});
    }
    cursor.endEditBlock();
    ui.contents->expandToDepth(0);

    if(!headings.empty()) setWindowTitle(headings.front().title);
    fitImages(); // обновляет preparedRevision
}

// Снимки окон — не шире области просмотра, с плавным масштабированием.
void HelpWindow::fitImages() {
    auto doc = ui.browser->document();
    const qreal dpr = ui.browser->devicePixelRatioF();
    const qreal available = std::max(200.0, ui.browser->viewport()->width() - 2 * doc->documentMargin() - 8);

    struct Image {
        int position;
        QTextImageFormat format;
    };
    std::vector<Image> images;
    for(auto block = doc->begin(); block.isValid(); block = block.next())
        for(auto it = block.begin(); !it.atEnd(); ++it)
            if(const auto fragment = it.fragment(); fragment.charFormat().isImageFormat())
                if(auto format = fragment.charFormat().toImageFormat(); !format.name().endsWith(u".svg"_s))
                    images.push_back({fragment.position(), format});

    QTextCursor cursor{doc};
    cursor.beginEditBlock();
    for(auto& [position, format]: images) {
        const QString name = format.name();
        auto it = originals.find(name);
        if(it == originals.end()) it = originals.insert(name, QImage{ui.browser->localPath(QUrl{name})});
        const QImage& original = *it;
        if(original.isNull()) continue;

        const QSizeF natural = QSizeF{original.size()} / HELP_IMAGE_SCALE;
        const qreal width = std::min(natural.width(), available);
        const QSizeF size{width, natural.height() * width / natural.width()};
        if(QSizeF{format.width(), format.height()} == size && dpr == lastDpr) continue;

        QImage scaled = original.scaled((size * dpr).toSize(), Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
        scaled.setDevicePixelRatio(dpr);
        doc->addResource(QTextDocument::ImageResource, QUrl{name}, scaled);
        doc->addResource(QTextDocument::ImageResource, doc->baseUrl().resolved(QUrl{name}), scaled);

        format.setWidth(size.width());
        format.setHeight(size.height());
        cursor.setPosition(position);
        cursor.setPosition(position + 1, QTextCursor::KeepAnchor);
        cursor.setCharFormat(format);
    }
    cursor.endEditBlock();
    lastDpr = dpr;
    preparedRevision = doc->revision();
}

const HelpWindow::Heading* HelpWindow::headingAt(int position) const {
    auto it = std::ranges::upper_bound(headings, position, {}, &Heading::position);
    return it == headings.begin() ? nullptr : &*std::prev(it);
}

void HelpWindow::syncContents() {
    const int position = ui.browser->cursorForPosition({4, 4}).position();
    const Heading* heading = headingAt(position);
    QSignalBlocker blocker{ui.contents};
    if(heading && heading->item) {
        ui.contents->setCurrentItem(heading->item);
        ui.contents->scrollToItem(heading->item);
    } else {
        ui.contents->clearSelection();
    }
}

// Все вхождения подсвечиваются в тексте, в списке — разделы с числом совпадений.
void HelpWindow::search(const QString& text) {
    ui.searchResults->clear();
    QList<QTextEdit::ExtraSelection> selections;
    if(text.trimmed().size() < 2) {
        ui.browser->setExtraSelections({});
        return;
    }

    QTextCharFormat highlight;
    highlight.setBackground(QColor{255, 220, 0});
    highlight.setForeground(Qt::black);

    auto doc = ui.browser->document();
    const Heading* section{};
    QListWidgetItem* item{};
    int count{};
    for(QTextCursor cursor = doc->find(text); !cursor.isNull(); cursor = doc->find(text, cursor)) {
        selections.push_back({cursor, highlight});
        const Heading* heading = headingAt(cursor.selectionStart());
        if(!item || heading != section) {
            section = heading;
            count = 0;
            item = new QListWidgetItem{ui.searchResults};
            item->setData(Qt::UserRole, cursor.selectionStart());
            item->setData(Qt::UserRole + 1, cursor.selectionEnd());
        }
        item->setText(u"%1 (%2)"_s.arg(section ? section->title : u"Начало"_s).arg(++count));
        item->setToolTip(item->text());
    }
    ui.browser->setExtraSelections(selections);
    if(!item) new QListWidgetItem{u"Ничего не найдено"_s, ui.searchResults};
}
