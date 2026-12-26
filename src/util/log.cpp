#include "log.h"

#include <fstream>


static std::ofstream gLog;
static nowtech::log::LogFormatConfig gLogConfig;

void initLog(char const * const aFilename) {
    gLog.open(aFilename);
    LogSenderStdOstream::init(&gLog);
    Log::init(gLogConfig);

    Log::registerTopic(lt::sysE,  " sys:err");
    Log::registerTopic(lt::sysW,  " sys:wrn");
    Log::registerTopic(lt::sysI,  " sys:inf");
    Log::registerTopic(lt::sysD,  " sys:deb");
    Log::registerTopic(lt::guiE,  " gui:err");
    Log::registerTopic(lt::guiW,  " gui:wrn");
    Log::registerTopic(lt::guiI,  " gui:inf");
    Log::registerTopic(lt::guiD,  " gui:deb");
    Log::registerTopic(lt::calE,  " cal:err");
    Log::registerTopic(lt::calW,  " cal:wrn");
    Log::registerTopic(lt::calI,  " cal:inf");
    Log::registerTopic(lt::calD,  " cal:deb");
    Log::registerTopic(lt::measE, "meas:err");
    Log::registerTopic(lt::measW, "meas:wrn");
    Log::registerTopic(lt::measI, "meas:inf");
    Log::registerTopic(lt::measD, "meas:deb");
    Log::registerCurrentTask("main");

    Log::i(lt::sysI) << "Logging started.";
}

void doneLog() {
    Log::i(lt::sysI) << "Logging shutdown.";
    Log::unregisterCurrentTask();
    Log::done();
    gLog.close();
}