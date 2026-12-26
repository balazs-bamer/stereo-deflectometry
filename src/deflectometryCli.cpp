// Stereo deflectometry on the command line, without Qt and itom: reads a YAML configuration, runs the experiment and
// writes the result as YAML. The progress goes to stderr. Ctrl+C cancels the run at its next check, and a second
// Ctrl+C kills the program.

#include "Deflectometry.h"
#include "util/Progress.h"
#include "util/log.h"

#include <yaml-cpp/yaml.h>

#include <atomic>
#include <cmath>
#include <csignal>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>


namespace {

constexpr int csExitOk        = 0;
constexpr int csExitError     = 1;
constexpr int csExitUsage     = 2;
constexpr int csExitCancelled = 128 + SIGINT;   // as the shell reports a program killed by Ctrl+C

std::atomic<bool> gInterrupted = false;
static_assert(std::atomic<bool>::is_always_lock_free);   // a signal handler may only use lock-free atomics

extern "C" void onInterrupt(int const aSignal) {
    gInterrupted.store(true);
    std::signal(aSignal, SIG_DFL);   // the next Ctrl+C kills
}

// Prints a line to stderr for each message, and when the progress in whole percents changes.
class ConsoleObserver final : public deflectometry::Observer {
private:
    std::mutex  mMutex;   // the computation may report from several threads
    int         mPercent = 0;
    std::string mText;

    void print() { std::cerr << '[' << mPercent << "%] " << mText << std::endl; }

public:
    void progress(double const aFraction) override {
        int const percent = static_cast<int>(std::lround(aFraction * 100.));
        std::lock_guard const lock(mMutex);
        if(percent != mPercent) {
            mPercent = percent;
            print();
        }
        else {} // nothing to do
    }

    void message(std::string const& aText) override {
        std::lock_guard const lock(mMutex);
        mText = aText;
        print();
    }

    bool cancelled() const override { return gInterrupted.load(); }
};

// Writes the experiment as YAML into a temporary file, then renames that over aPath. So a failure leaves an
// existing file as it was. Throws on any error.
void writeResult(deflectometry::Deflectometry const& aExperiment, std::filesystem::path const& aPath) {
    YAML::Emitter emitter;
    aExperiment.exportTo(emitter);
    if(!emitter.good()) {
        throw std::runtime_error("YAML emitter: " + emitter.GetLastError());
    }
    else {} // nothing to do
    std::filesystem::path temporary = aPath;
    temporary += ".tmp";
    {
        std::ofstream file(temporary, std::ios::binary);
        file << emitter.c_str() << '\n';   // the emitter doesn't end the last line
        if(!file.flush()) {
            throw std::runtime_error("can't write " + temporary.string());
        }
        else {} // nothing to do
    }
    std::filesystem::rename(temporary, aPath);
}

} // namespace


int main(int aArgc, char* aArgv[]) {
    initLog("deflectometryCli.log");
    Log::i<Log::info>(lt::sys) << "deflectometryCli";

    int result = csExitOk;
    if(aArgc < 2 || aArgc > 3) {
        std::cerr << "Usage: " << aArgv[0] << " <configuration.yaml> [<result.yaml>]\n";
    }
    else {
        try {
            deflectometry::Deflectometry experiment(YAML::LoadFile(aArgv[1]));
            if(!experiment.isSimulation()) {
                throw std::invalid_argument("Only simulation is allowed in command line run.");
            }
            else {} // nothing to do
            std::signal(SIGINT, onInterrupt);
            ConsoleObserver observer;
            experiment.run(observer);
            std::signal(SIGINT, SIG_DFL);
            if(aArgc == 3) {
                writeResult(experiment, aArgv[2]);
            }
            else {} // nothing to do
        }
        catch(deflectometry::Cancelled const&) {
            std::cerr << "Cancelled\n";
            result = csExitCancelled;
        }
        catch(std::exception const& aException) {
            std::cerr << "Error: " << aException.what() << '\n';
            result = csExitError;
        }
    }
    doneLog();
    return result;
}
