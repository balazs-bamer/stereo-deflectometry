#include "log.h"

#include <fstream>


std::ofstream gLog;

void initLog(char const * const aFilename) {
    gLog.open(aFilename);
    nowtech::log::LogFormatConfig logConfig;
    LogSenderStdOstream::init(&gLog);
    Log::init(logConfig);

    Log::registerTopic(lt::sys, " sys");
    Log::registerTopic(lt::gui, " gui");
    Log::registerTopic(lt::cal, " cal");
    Log::registerTopic(lt::meas, "meas");
    Log::registerCurrentTask("main");

    Log::i<Log::info>(lt::sys) << "Logging started.";
}

void doneLog() {
    Log::i<Log::info>(lt::sys) << "Logging shutdown.";
    Log::unregisterCurrentTask();
    Log::done();
    gLog.close();
}