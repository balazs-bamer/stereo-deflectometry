#include "exceptionText.h"

#ifdef __GNUG__
#include <cxxabi.h>
#endif

#include <cstdlib>
#include <typeinfo>


namespace deflectometry::gui {

namespace {

// The dynamic type of an exception. It often tells more than the message: YAML::TypedBadConversion<bool>
// against "bad conversion".
QString getTypeName(const std::exception& aException) {
    const char* const name = typeid(aException).name();
#ifdef __GNUG__
    int status = -1;
    char* const demangled = abi::__cxa_demangle(name, nullptr, nullptr, &status);
    const QString result = QString::fromLatin1(status == 0 ? demangled : name);
    std::free(demangled);
    return result;
#else
    return QString::fromLatin1(name);
#endif
}

} // namespace


QString describeException(const std::exception& aException) {
    return QString("%1\nException: %2").arg(QString::fromLocal8Bit(aException.what()), getTypeName(aException));
}

} // namespace deflectometry::gui
