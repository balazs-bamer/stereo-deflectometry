#include "ParameterForm.h"
#include "itomPlugin.h"

#include "common/apiFunctionsInc.h"
#include "common/paramMeta.h"

#include <QCheckBox>
#include <QComboBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QSignalBlocker>
#include <QStringList>
#include <QWidget>

#include <cstddef>
#include <utility>


namespace deflectometry::gui {

ParameterForm::ParameterForm(QWidget* aParent, ChangeHandler aOnChange)
    : QScrollArea(aParent), mOnChange(std::move(aOnChange)) {
    setWidgetResizable(true);
}


void ParameterForm::setParameters(const QMap<QString, ito::Param>& aParameters) {
    if (!hasSameEditors(aParameters)) {
        rebuild(aParameters);
    }
    for (auto& [name, entry] : mEntries) {
        entry.mParameter = aParameters.value(name);
        showValue(entry);
    }
}


void ParameterForm::clear() {
    mEntries.clear();
    if (QWidget* content = takeWidget()) {
        content->deleteLater(); // its editor may be in a signal handler
    }
}


std::optional<ParameterForm::Editor> ParameterForm::getEditor(const ito::Param& aParameter) {
    const ito::ParamMeta* const meta = aParameter.getConstMeta();
    switch (aParameter.getType()) {
    case ito::ParamBase::Int:
        if (meta != nullptr && meta->getType() == ito::ParamMeta::rttiIntMeta) {
            const auto* const intMeta = static_cast<const ito::IntMeta*>(meta);
            if (intMeta->getRepresentation() == ito::ParamMeta::Boolean ||
                (intMeta->getMin() == 0 && intMeta->getMax() == 1)) {
                return Editor::Check;
            }
        }
        return Editor::Text;
    case ito::ParamBase::String:
        if (meta != nullptr && meta->getType() == ito::ParamMeta::rttiStringMeta &&
            !(aParameter.getFlags() & ito::ParamBase::Readonly)) {
            const auto* const stringMeta = static_cast<const ito::StringMeta*>(meta);
            if (stringMeta->getStringType() == ito::StringMeta::String && stringMeta->getLen() > 0) {
                return Editor::Choice;
            }
        }
        return Editor::Text;
    case ito::ParamBase::Char:
    case ito::ParamBase::Double:
    case ito::ParamBase::IntArray:
    case ito::ParamBase::DoubleArray:
        return Editor::Text;
    default:
        return std::nullopt;
    }
}


bool ParameterForm::hasSameEditors(const QMap<QString, ito::Param>& aParameters) const {
    std::size_t count = 0;
    for (auto parameter = aParameters.cbegin(); parameter != aParameters.cend(); ++parameter) {
        const std::optional<Editor> editor = getEditor(parameter.value());
        if (editor) {
            const auto entry = mEntries.find(parameter.key());
            if (entry == mEntries.end() || entry->second.mEditor != *editor) {
                return false;
            }
            ++count;
        }
    }
    return count == mEntries.size();
}


void ParameterForm::rebuild(const QMap<QString, ito::Param>& aParameters) {
    clear();
    auto* content = new QWidget;
    auto* layout  = new QFormLayout(content);
    for (auto parameter = aParameters.cbegin(); parameter != aParameters.cend(); ++parameter) {
        const std::optional<Editor> editor = getEditor(parameter.value());
        if (editor) {
            QWidget* const widget = createWidget(*editor, parameter.key(), content);
            auto* const    label  = new QLabel(parameter.key(), content);
            const QString  info   = QString::fromLatin1(parameter.value().getInfo());
            label->setToolTip(info);
            widget->setToolTip(info);
            layout->addRow(label, widget);
            mEntries.emplace(parameter.key(), Entry{parameter.value(), *editor, widget});
        }
    }
    setWidget(content);
}


QWidget* ParameterForm::createWidget(Editor aEditor, const QString& aName, QWidget* aParent) {
    switch (aEditor) {
    case Editor::Check: {
        auto* box = new QCheckBox(aParent);
        connect(box, &QCheckBox::clicked, box, [this, aName](bool aChecked) { changeFlag(aName, aChecked); });
        return box;
    }
    case Editor::Choice: {
        auto* list = new QComboBox(aParent);
        connect(list, &QComboBox::activated, list,
                [this, aName, list]() { changeText(aName, list->currentText()); });
        return list;
    }
    default: {
        // Applied on Enter and when leaving the field, only if edited.
        auto* field = new QLineEdit(aParent);
        connect(field, &QLineEdit::editingFinished, field, [this, aName, field]() {
            if (field->isModified()) {
                field->setModified(false);
                changeText(aName, field->text());
            }
        });
        return field;
    }
    }
}


void ParameterForm::showValue(const Entry& aEntry) {
    const ito::Param& parameter = aEntry.mParameter;
    aEntry.mWidget->setEnabled(!(parameter.getFlags() & ito::ParamBase::Readonly));
    const QSignalBlocker blocker(aEntry.mWidget);
    switch (aEntry.mEditor) {
    case Editor::Check:
        static_cast<QCheckBox*>(aEntry.mWidget)->setChecked(parameter.getVal<int>() != 0);
        break;
    case Editor::Choice: {
        auto* const       list  = static_cast<QComboBox*>(aEntry.mWidget);
        const auto* const meta  = static_cast<const ito::StringMeta*>(parameter.getConstMeta());
        QStringList       items;
        for (int i = 0; i < meta->getLen(); ++i) {
            items << QString::fromLatin1(meta->getString(i));
        }
        QStringList shownItems;
        for (int i = 0; i < list->count(); ++i) {
            shownItems << list->itemText(i);
        }
        if (items != shownItems) {
            list->clear();
            list->addItems(items);
        }
        list->setCurrentIndex(list->findText(getValueText(parameter)));
        break;
    }
    default: {
        auto* const field = static_cast<QLineEdit*>(aEntry.mWidget);
        if (!field->isModified()) {
            field->setText(getValueText(parameter));
        }
        break;
    }
    }
}


void ParameterForm::changeFlag(const QString& aName, bool aChecked) {
    const auto entry = mEntries.find(aName);
    if (entry != mEntries.end()) {
        ito::ParamBase value(entry->second.mParameter);
        value.setVal<int>(aChecked ? 1 : 0);
        mOnChange(value, apiValidateParam(entry->second.mParameter, value, false, true));
    }
}


void ParameterForm::changeText(const QString& aName, const QString& aText) {
    const auto entry = mEntries.find(aName);
    if (entry != mEntries.end()) {
        ito::ParamBase value(entry->second.mParameter);
        const ito::RetVal check = setValueFromText(entry->second.mParameter, aText, value);
        mOnChange(value, check);
    }
}

} // namespace deflectometry::gui
