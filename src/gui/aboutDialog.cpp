#include "aboutDialog.h"

#include "AddInManager/addInManager.h"
#include "AddInManager/pluginModel.h"
#include "FigureOrganizer/designerWidgetOrganizer.h"

#include <QDialog>
#include <QDialogButtonBox>
#include <QHeaderView>
#include <QLabel>
#include <QList>
#include <QTreeView>
#include <QVBoxLayout>


namespace deflectometry::gui {

namespace {

int countLoadErrors(const QList<ito::PluginLoadStatus>& aStatuses) {
    int errors = 0;
    for (const ito::PluginLoadStatus& status : aStatuses) {
        for (const auto& message : status.messages) {
            if (message.first & ito::plsfError) {
                ++errors;
            }
        }
    }
    return errors;
}

} // namespace


QString describeLoadResult(ito::AddInManager& aAddInManager, const ito::RetVal& aLoadResult,
                           ito::DesignerWidgetOrganizer& aPlotPlugins) {
    const int errors = countLoadErrors(aAddInManager.getPluginLoadStatus()) +
                       countLoadErrors(aPlotPlugins.getPluginLoadStatus());
    QString text = QString("%1 plugins and %2 plot plugins loaded, %3 load errors")
        .arg(aAddInManager.getTotalNumAddIns())
        .arg(aPlotPlugins.getPossibleFigureClasses(0, 0, 0).size()) // all of them
        .arg(errors);
    if (aLoadResult.containsError()) {
        text += QString(" (%1)").arg(QString::fromLatin1(aLoadResult.errorMessage()));
    }
    return text;
}


void showAboutDialog(QWidget* aParent, ito::AddInManager& aAddInManager, const QString& aLoadSummary) {
    QDialog dialog(aParent);
    dialog.setWindowTitle("About Stereo deflectometry");
    dialog.resize(1000, 650);
    auto* layout = new QVBoxLayout(&dialog);

    auto* pluginView = new QTreeView(&dialog);
    pluginView->setModel(aAddInManager.getPluginModel());
    pluginView->header()->setSectionResizeMode(QHeaderView::ResizeToContents);
    layout->addWidget(pluginView);
    layout->addWidget(new QLabel(aLoadSummary, &dialog));

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    dialog.exec();
}

} // namespace deflectometry::gui
