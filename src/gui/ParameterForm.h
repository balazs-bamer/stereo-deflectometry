#ifndef DEFLECTOMETRY_GUI_PARAMETER_FORM_H
#define DEFLECTOMETRY_GUI_PARAMETER_FORM_H

#include "common/param.h"
#include "common/retVal.h"

#include <QMap>
#include <QScrollArea>
#include <QString>

#include <functional>
#include <map>
#include <optional>

class QWidget;


namespace deflectometry::gui {

// The parameters of a plugin as a form: a check box for a flag, a drop-down list for a fixed choice of strings and a
// text field for the other numbers, strings and number lists. Other types are left out. Read-only ones are disabled,
// and a read-only string is a text field, which shows its value even if it is not among its choices.
// A changed value goes to the change handler with the result of checking it against the parameter.
class ParameterForm final : public QScrollArea {
public:
    using ChangeHandler = std::function<void(const ito::ParamBase& aValue, const ito::RetVal& aCheck)>;

private:
    enum class Editor { Text, Check, Choice };

    struct Entry {
        ito::Param mParameter; // the last one from the plugin
        Editor     mEditor;
        QWidget*   mWidget;
    };

    ChangeHandler            mOnChange;
    std::map<QString, Entry> mEntries;

public:
    ParameterForm(QWidget* aParent, ChangeHandler aOnChange);

    // Updates the values, or builds the form anew if the parameters or their editors differ.
    void setParameters(const QMap<QString, ito::Param>& aParameters);

    void clear();

private:
    static std::optional<Editor> getEditor(const ito::Param& aParameter);

    bool hasSameEditors(const QMap<QString, ito::Param>& aParameters) const;

    void rebuild(const QMap<QString, ito::Param>& aParameters);

    QWidget* createWidget(Editor aEditor, const QString& aName, QWidget* aParent);

    // A text being edited stays.
    static void showValue(const Entry& aEntry);

    void changeFlag(const QString& aName, bool aChecked);

    void changeText(const QString& aName, const QString& aText);
};

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_PARAMETER_FORM_H
