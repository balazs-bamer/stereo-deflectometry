#include "itomPlugin.h"

#include "AddInManager/addInManager.h"
#include "common/apiFunctionsInc.h"

#include <QRegularExpression>
#include <QSharedPointer>
#include <QStringList>

#include <limits>
#include <vector>


namespace deflectometry::gui {

namespace {

QString getNumberText(int aValue) {
    return QString::number(aValue);
}


QString getNumberText(double aValue) {
    return QString::number(aValue, 'g', 15); // 15 significant digits survive the way back
}


template <typename T>
QString getListText(const T* aValues, int aCount) {
    QStringList texts;
    for (int i = 0; i < aCount; ++i) {
        texts << getNumberText(aValues[i]);
    }
    return texts.join(", ");
}


// Reads a list like "0, 0, 640, 480", each item by aRead(item, isNumber). False if an item is no number.
template <typename T, typename Read>
bool readList(const QString& aText, Read aRead, std::vector<T>& aValues) {
    static const QRegularExpression separators("[,;\\s]+");
    for (const QString& item : aText.split(separators, Qt::SkipEmptyParts)) {
        bool isNumber = false;
        aValues.push_back(aRead(item, isNumber));
        if (!isNumber) {
            return false;
        }
    }
    return true;
}

} // namespace


const ito::Param* getCameraParameter(const QVector<ito::Param>& aMandatory, const QVector<ito::Param>& aOptional) {
    const QVector<ito::Param>& parameters = aMandatory.isEmpty() ? aOptional : aMandatory;
    if (parameters.isEmpty()) {
        return nullptr;
    }
    switch (parameters.first().getType()) {
    case ito::ParamBase::Char:
    case ito::ParamBase::Int:
    case ito::ParamBase::Double:
    case ito::ParamBase::String:
        return &parameters.first();
    default:
        return nullptr;
    }
}


QString getValueText(const ito::Param& aParameter) {
    switch (aParameter.getType()) {
    case ito::ParamBase::Char:
        return getNumberText(aParameter.getVal<char>());
    case ito::ParamBase::Int:
        return getNumberText(aParameter.getVal<int>());
    case ito::ParamBase::Double:
        return getNumberText(aParameter.getVal<double>());
    case ito::ParamBase::IntArray:
        return getListText(aParameter.getVal<int*>(), aParameter.getLen());
    case ito::ParamBase::DoubleArray:
        return getListText(aParameter.getVal<double*>(), aParameter.getLen());
    default:
        return QString::fromLatin1(aParameter.getVal<char*>()); // itom strings are Latin-1
    }
}


ito::RetVal setValueFromText(const ito::Param& aParameter, const QString& aText, ito::ParamBase& aValue) {
    bool isNumber = true;
    switch (aParameter.getType()) {
    case ito::ParamBase::Char: {
        const int value = aText.trimmed().toInt(&isNumber);
        isNumber = isNumber && value >= std::numeric_limits<char>::min() && value <= std::numeric_limits<char>::max();
        aValue.setVal<char>(static_cast<char>(value));
        break;
    }
    case ito::ParamBase::Int:
        aValue.setVal<int>(aText.trimmed().toInt(&isNumber));
        break;
    case ito::ParamBase::Double:
        aValue.setVal<double>(aText.trimmed().toDouble(&isNumber));
        break;
    case ito::ParamBase::IntArray: {
        std::vector<int> values;
        isNumber = readList(aText, [](const QString& aItem, bool& aIsNumber) { return aItem.toInt(&aIsNumber); },
                            values);
        aValue.setVal<int*>(values.data(), static_cast<int>(values.size()));
        break;
    }
    case ito::ParamBase::DoubleArray: {
        std::vector<double> values;
        isNumber = readList(aText, [](const QString& aItem, bool& aIsNumber) { return aItem.toDouble(&aIsNumber); },
                            values);
        aValue.setVal<double*>(values.data(), static_cast<int>(values.size()));
        break;
    }
    default:
        aValue.setVal<const char*>(aText.toLatin1().constData());
        break;
    }
    if (!isNumber) {
        return ito::RetVal::format(ito::retError, 0, "%s: '%s' is not a valid number or list of numbers",
                                   aParameter.getName(), aText.toLatin1().constData());
    }
    return apiValidateParam(aParameter, aValue, false, true);
}


ito::RetVal openGrabber(ito::AddInManager& aAddInManager, const QString& aName, const QString& aCamera,
                        ito::AddInDataIO*& aGrabber) {
    aGrabber = nullptr;
    int                  index     = -1;
    QVector<ito::Param>* mandatory = nullptr;
    QVector<ito::Param>* optional  = nullptr;
    ito::RetVal          result    = aAddInManager.getInitParams(aName, ito::typeDataIO, &index, mandatory, optional);
    if (result.containsError() || index < 0) {
        if(result.containsError()) {
            Log::i(lt::guiE) << "openGrabber: failed to init grabber: " << std::string(result.errorMessage());
            return result;   
        }
        else {
            auto const error = std::string("No plugin ") + aName.toStdString();
            Log::i(lt::guiE) << "openGrabber: failed to init grabber: " << error;
            return ito::RetVal::format(ito::retError, 0, error.c_str());
        }
    }
    QVector<ito::ParamBase> mandatoryValues(mandatory->cbegin(), mandatory->cend());
    QVector<ito::ParamBase> optionalValues(optional->cbegin(), optional->cend());
    const ito::Param* const parameter = getCameraParameter(*mandatory, *optional);
    if (parameter != nullptr) {
        ito::ParamBase& value = mandatoryValues.isEmpty() ? optionalValues.first() : mandatoryValues.first();
        result += setValueFromText(*parameter, aCamera, value);
    }
    if (!result.containsError()) {
        ito::AddInDataIO* grabber = nullptr;
        result += aAddInManager.initAddIn(index, aName, &grabber, &mandatoryValues, &optionalValues, false, nullptr);
        if (!result.containsError()) { // else initAddIn has closed it
            aGrabber = grabber;
        }
        else {
            Log::i(lt::guiE) << "openGrabber: failed to init grabber: " << std::string(result.errorMessage());
        }
    }
    return result;
}


ito::RetVal applySettings(ito::AddInDataIO& aGrabber, const std::map<std::string, std::string>& aSettings) {
    ito::RetVal result;
    for (const auto& [name, text] : aSettings) {
        const QSharedPointer<ito::Param> parameter(new ito::Param(name.c_str()));
        ito::RetVal setting = callPlugin(aGrabber, "getParam", Q_ARG(QSharedPointer<ito::Param>, parameter));
        if (!setting.containsError()) {
            const QSharedPointer<ito::ParamBase> value(new ito::ParamBase(*parameter));
            setting += setValueFromText(*parameter, QString::fromStdString(text), *value);
            if (!setting.containsError()) {
                setting += callPlugin(aGrabber, "setParam", Q_ARG(QSharedPointer<ito::ParamBase>, value));
            }
        }
        result += setting;
    }
    return result;
}


int getBits(ito::AddInDataIO& aGrabber) {
    const QSharedPointer<ito::Param> parameter(new ito::Param("bpp"));
    const ito::RetVal result = callPlugin(aGrabber, "getParam", Q_ARG(QSharedPointer<ito::Param>, parameter));
    return !result.containsError() && parameter->getType() == ito::ParamBase::Int ? parameter->getVal<int>() : 8;
}

} // namespace deflectometry::gui
