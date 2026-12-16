#pragma once

#include <QHash>
#include <QImage>
#include <QMainWindow>

// Окно «Руководство»: gui/doc/README.md из ресурсов (:/doc) в QTextBrowser,
// слева — дерево разделов и поиск по тексту. Взято из АРМ «Катехизис» (KT_XXX/helpwindow.*).
class HelpWindow final : public QMainWindow {
    struct {
        class HelpBrowser* browser;
        class QSplitter* splitter;
        class QTabWidget* sideTabs;
        class QTreeWidget* contents;
        class QLineEdit* searchEdit;
        class QListWidget* searchResults;
        class QAction* sideAction;
    } ui{};

    struct Heading {
        int position; // начало блока заголовка в документе
        QString title;
        QString anchor;
        class QTreeWidgetItem* item;
    };
    std::vector<Heading> headings; // по возрастанию position
    QHash<QString, QImage> originals; // снимки в исходном размере (2x)
    qreal lastDpr{};
    int preparedRevision{-1}; // QTextDocument::revision() после prepareDocument/fitImages

    explicit HelpWindow(QWidget* parent);

public:
    ~HelpWindow() override;
    // Показывает (создаёт при первом вызове) окно справки; parent — главное окно.
    static void showHelp(QWidget* parent);
    // Якорь заголовка как на GitHub: «Вкладка «Измерения»» -> «вкладка-измерения».
    static QString headingAnchor(const QString& title);

protected:
    void closeEvent(QCloseEvent* event) override;

private:
    void prepareDocument();
    void fitImages();
    void search(const QString& text);
    void syncContents();
    const Heading* headingAt(int position) const;
    void setSideVisible(bool visible);
};
