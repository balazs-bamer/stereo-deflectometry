#ifndef DEFLECTOMETRY_GUI_ITOM_PLUGIN_H
#define DEFLECTOMETRY_GUI_ITOM_PLUGIN_H

// Calls to itom plugins, their parameters as text, and opening a grabber plugin.

#include "../util/log.h"

#include "common/addInInterface.h"
#include "common/sharedStructuresQt.h"

#include <QCoreApplication>
#include <QEventLoop>
#include <QMetaObject>
#include <QString>
#include <QThread>
#include <QVector>

#include <map>
#include <string>
#include <utility>

namespace ito {
class AddInManager;
}


namespace deflectometry::gui {

// Timeouts of itom plugin calls in milliseconds: opening and closing a plugin, and any other call. A plugin working
// longer sets its alive flag regularly.
constexpr int csPluginInitTimeout = 30000;
constexpr int csPluginTimeout     = 5000;


// Calls a slot of a plugin, which runs in its own thread, and waits for it. The semaphore is the slot's last argument.
// In the GUI thread, events other than user input are processed meanwhile, as itom's AddInManager does.
template <typename... Args>
ito::RetVal callPlugin(ito::AddInBase& aPlugin, const char* aSlot, Args&&... aArgs) {
    ItomSharedSemaphoreLocker locker(new ItomSharedSemaphore());
    if (!QMetaObject::invokeMethod(&aPlugin, aSlot, std::forward<Args>(aArgs)...,
                                   Q_ARG(ItomSharedSemaphore*, locker.getSemaphore()))) {
        ito::RetVal result = ito::RetVal::format(ito::retError, 0, "Could not call %s of the plugin", aSlot);
        Log::i(lt::guiE) << "callPlugin: " << std::string(result.errorMessage());
        return result;
    }
    const bool inGuiThread = QThread::currentThread() == QCoreApplication::instance()->thread();
    while (!(inGuiThread ? locker->waitAndProcessEvents(csPluginTimeout, QEventLoop::ExcludeUserInputEvents)
                         : locker->wait(csPluginTimeout))) {
        if (!aPlugin.isAlive()) {
            ito::RetVal result = ito::RetVal::format(ito::retError, 0, "Timeout calling %s of the plugin", aSlot);
            Log::i(lt::guiE) << "callPlugin: " << std::string(result.errorMessage());
            return result;
        }
    }
    return locker->returnValue;
}


// The init parameter choosing the camera: the plugin's first one, mandatory before optional, e.g. cameraNumber for
// OpenCVGrabber and V4L2. Null if the plugin has none, or one a text can't give. The others keep their defaults, so
// FileGrabber, whose first is fileFilter and which needs sourceFolder too, can't be opened this way.
const ito::Param* getCameraParameter(const QVector<ito::Param>& aMandatory, const QVector<ito::Param>& aOptional);

// The value of a number, string or number list parameter as text.
QString getValueText(const ito::Param& aParameter);

// Sets aValue, a copy of aParameter, from aText, and checks it against the parameter's range or choices.
ito::RetVal setValueFromText(const ito::Param& aParameter, const QString& aText, ito::ParamBase& aValue);

// Opens the grabber plugin aName, its camera init parameter (see getCameraParameter()) set from aCamera, the others at
// their defaults. It isn't started. On failure aGrabber stays null.
ito::RetVal openGrabber(ito::AddInManager& aAddInManager, const QString& aName, const QString& aCamera,
                        ito::AddInDataIO*& aGrabber);

// Sets the camera-specific settings of a configuration, name and value as text, on an opened grabber. Each value is
// checked against the plugin's parameter of that name.
ito::RetVal applySettings(ito::AddInDataIO& aGrabber, const std::map<std::string, std::string>& aSettings);

// The significant bits of the grabber's images, its bpp parameter, or 8 without it.
int getBits(ito::AddInDataIO& aGrabber);

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_ITOM_PLUGIN_H
