#ifndef DEFLECTOMETRY_GUI_CONFIGURATION_FILE_H
#define DEFLECTOMETRY_GUI_CONFIGURATION_FILE_H

#include <memory>

class QMainWindow;

namespace deflectometry {
class Deflectometry;
}


namespace deflectometry::gui {

// File/Open: chooses a YAML configuration and builds the deflectometry experiment from it. On failure aExperiment
// stays as it was, and a message box tells why.
void openConfiguration(QMainWindow& aWindow, std::unique_ptr<deflectometry::Deflectometry>& aExperiment);

// File/Save: chooses a file name and writes the deflectometry experiment there. On failure an existing file stays as it
// was, and a message box tells why.
void saveConfiguration(QMainWindow& aWindow, const deflectometry::Deflectometry& aExperiment);

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_CONFIGURATION_FILE_H
