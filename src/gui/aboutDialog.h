#ifndef DEFLECTOMETRY_GUI_ABOUT_DIALOG_H
#define DEFLECTOMETRY_GUI_ABOUT_DIALOG_H

#include "common/retVal.h"

#include <QString>

class QWidget;

namespace ito {
class AddInManager;
class DesignerWidgetOrganizer;
}


namespace deflectometry::gui {

// The summary of loading the itom plugins and the plot plugins: how many are loaded, how many load errors there are,
// and the error of aLoadResult.
QString describeLoadResult(ito::AddInManager& aAddInManager, const ito::RetVal& aLoadResult,
                           ito::DesignerWidgetOrganizer& aPlotPlugins);

// Help/About: the itom plugins found and the summary of loading them.
void showAboutDialog(QWidget* aParent, ito::AddInManager& aAddInManager, const QString& aLoadSummary);

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_ABOUT_DIALOG_H
