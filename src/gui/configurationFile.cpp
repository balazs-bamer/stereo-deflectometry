#include "configurationFile.h"
#include "exceptionText.h"

#include "Deflectometry.h"
#include "../util/log.h"

#include <yaml-cpp/yaml.h>

#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QMainWindow>
#include <QMessageBox>
#include <QSaveFile>
#include <QStatusBar>
#include <QString>
#include <QTextStream>


namespace deflectometry::gui {

namespace {

// The line of the YAML file an exception points to, with its number. Empty if it has no position.
// yaml-cpp counts lines from 0, its messages from 1.
QString getSourceLine(const QString& aFileName, const YAML::Mark& aMark) {
    QString result;
    QFile file(aFileName);
    if (!aMark.is_null() && aMark.line >= 0 && file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        QTextStream stream(&file);
        for (int i = 0; i < aMark.line && !stream.atEnd(); ++i) {
            stream.readLine();
        }
        if (!stream.atEnd()) {
            result = QString("Line %1: %2").arg(aMark.line + 1).arg(stream.readLine());
        }
    }
    return result;
}


// Builds the deflectometry experiment from a YAML configuration. Returns the error: the exception's message,
// its type and the YAML line it points to. Empty on success. On failure aExperiment stays as it was.
QString loadConfiguration(const QString& aFileName, std::unique_ptr<deflectometry::Deflectometry>& aExperiment) {
    QString error;
    try {
        const YAML::Node root = YAML::LoadFile(QFile::encodeName(aFileName).toStdString());
        aExperiment = std::make_unique<deflectometry::Deflectometry>(root);
    }
    catch (const YAML::Exception& exception) {
        error = describeException(exception);
        const QString line = getSourceLine(aFileName, exception.mark);
        if (!line.isEmpty()) {
            error += "\n" + line;
        }
    }
    catch (const std::exception& exception) {
        error = describeException(exception);
    }
    catch (...) {
        error = "Unknown exception, not derived from std::exception";
    }
    if(!error.isEmpty()) {
        Log::i(lt::sysE) << "loadConfiguration: " << error.toStdString();
    }
    else {} // nothing to do
    return error;
}


// Writes the deflectometry experiment as YAML. Returns the error, empty on success. QSaveFile replaces the file
// only when everything is written, so on failure an existing file stays as it was.
QString writeConfiguration(const QString& aFileName, const deflectometry::Deflectometry& aExperiment) {
    QString error;
    try {
        YAML::Emitter emitter;
        aExperiment.exportTo(emitter);
        if (!emitter.good()) {
            error = QString("YAML emitter: %1").arg(QString::fromStdString(emitter.GetLastError()));
        }
        else {
            QSaveFile file(aFileName);
            const qint64 size = static_cast<qint64>(emitter.size());
            if (!file.open(QIODevice::WriteOnly | QIODevice::Text) || file.write(emitter.c_str(), size) != size ||
                file.write("\n", 1) != 1 || !file.commit()) { // the emitter doesn't end the last line
                error = file.errorString();
            }
        }
    }
    catch (const std::exception& exception) {
        error = describeException(exception);
    }
    catch (...) {
        error = "Unknown exception, not derived from std::exception";
    }
    if(!error.isEmpty()) {
        Log::i(lt::sysE) << "loadConfiguration: " << error.toStdString();
    }
    else {} // nothing to do
    return error;
}

} // namespace


void openConfiguration(QMainWindow& aWindow, std::unique_ptr<deflectometry::Deflectometry>& aExperiment) {
    // Like itom's File/Open: starts in the current directory, which follows the last chosen file, and
    // keeps the last filter.
    static QString selectedFilter;
    const QString fileName = QFileDialog::getOpenFileName(
        &aWindow, "Open configuration", QDir::currentPath(), "YAML files (*.yaml *.yml);;All files (*)",
        &selectedFilter);
    if (fileName.isEmpty()) {
        return;
    }
    QDir::setCurrent(QFileInfo(fileName).path());

    const QString error = loadConfiguration(fileName, aExperiment);
    if (error.isEmpty()) {
        aWindow.setWindowTitle(QString("Stereo deflectometry - %1").arg(QFileInfo(fileName).fileName()));
        aWindow.statusBar()->showMessage(QString("Loaded %1").arg(fileName));
    }
    else {
        aWindow.statusBar()->showMessage(QString("Could not load %1").arg(fileName));
        QMessageBox box(QMessageBox::Critical, "Open configuration",
                        QString("Could not create the deflectometry experiment from\n%1\n\n%2").arg(fileName, error),
                        QMessageBox::Ok, &aWindow);
        box.setTextFormat(Qt::PlainText); // the YAML line may look like rich text
        box.exec();
    }
}


void saveConfiguration(QMainWindow& aWindow, const deflectometry::Deflectometry& aExperiment) {
    // Like itom's Save As: starts in the current directory, which follows the last chosen file, and keeps the
    // last filter. The dialog asks before overwriting a file.
    static QString selectedFilter;
    const QString fileName = QFileDialog::getSaveFileName(
        &aWindow, "Save configuration", QDir::currentPath(), "YAML files (*.yaml *.yml);;All files (*)",
        &selectedFilter);
    if (fileName.isEmpty()) {
        return;
    }
    QDir::setCurrent(QFileInfo(fileName).path());

    const QString error = writeConfiguration(fileName, aExperiment);
    if (error.isEmpty()) {
        aWindow.setWindowTitle(QString("Stereo deflectometry - %1").arg(QFileInfo(fileName).fileName()));
        aWindow.statusBar()->showMessage(QString("Saved %1").arg(fileName));
    }
    else {
        aWindow.statusBar()->showMessage(QString("Could not save %1").arg(fileName));
        QMessageBox box(QMessageBox::Critical, "Save configuration",
                        QString("Could not write the deflectometry experiment to\n%1\n\n%2").arg(fileName, error),
                        QMessageBox::Ok, &aWindow);
        box.setTextFormat(Qt::PlainText);
        box.exec();
    }
}

} // namespace deflectometry::gui
