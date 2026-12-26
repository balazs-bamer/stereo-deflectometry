#ifndef DEFLECTOMETRY_GUI_EXCEPTION_TEXT_H
#define DEFLECTOMETRY_GUI_EXCEPTION_TEXT_H

#include <QString>

#include <exception>


namespace deflectometry::gui {

// The message of an exception, and in the next line its dynamic type.
QString describeException(const std::exception& aException);

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_EXCEPTION_TEXT_H
