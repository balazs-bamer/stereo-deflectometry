#ifndef DEFLECTOMETRY_LOG
#define DEFLECTOMETRY_LOG

#include "LogAppInterfaceStd.h"
#include "LogConverterCustomText.h"
#include "LogSenderStdOstream.h"
#include "LogQueueStdCircular.h"
#include "LogMessageCompact.h"
#include "LogMessageVariant.h"
#include "Log.h"

constexpr size_t cgThreadCount = 16;

namespace lt {  // suffixes: Error, Warning, Info, Debug
    inline nowtech::log::TopicInstance sysE;
    inline nowtech::log::TopicInstance sysW;
    inline nowtech::log::TopicInstance sysI;
    inline nowtech::log::TopicInstance sysD;
    inline nowtech::log::TopicInstance guiE;
    inline nowtech::log::TopicInstance guiW;
    inline nowtech::log::TopicInstance guiI;
    inline nowtech::log::TopicInstance guiD;
    inline nowtech::log::TopicInstance calE;
    inline nowtech::log::TopicInstance calW;
    inline nowtech::log::TopicInstance calI;
    inline nowtech::log::TopicInstance calD;
    inline nowtech::log::TopicInstance measE;
    inline nowtech::log::TopicInstance measW;
    inline nowtech::log::TopicInstance measI;
    inline nowtech::log::TopicInstance measD;
}

constexpr nowtech::log::TaskId cgMaxTaskCount = cgThreadCount + 1;
constexpr bool cgAllowRegistrationLog = true;
constexpr bool cgLogFromIsr = false;
constexpr size_t cgTaskShutdownSleepPeriod = 100u;
constexpr bool cgArchitecture64 = true;
constexpr uint8_t cgAppendStackBufferSize = 100u;
constexpr bool cgAppendBasePrefix = true;
constexpr bool cgAlignSigned = false;
using AtomicBufferType = int32_t;
constexpr size_t cgAtomicBufferExponent = 14u;
constexpr AtomicBufferType cgAtomicBufferInvalidValue = 1234546789;
constexpr size_t cgTransmitBufferSize = 4096u;
constexpr size_t cgPayloadSize = 512u;
constexpr bool cgSupportFloatingPoint = true;
constexpr size_t cgQueueSize = 4096u;
constexpr nowtech::log::LogTopic cgMaxTopicCount = 16;
constexpr nowtech::log::TaskRepresentation cgTaskRepresentation = nowtech::log::TaskRepresentation::cName;
constexpr size_t cgDirectBufferSize = 0u;
constexpr nowtech::log::ErrorLevel cgErrorLevel = nowtech::log::ErrorLevel::All;

using LogAppInterface = nowtech::log::AppInterfaceStd<cgMaxTaskCount, cgLogFromIsr, cgTaskShutdownSleepPeriod>;
constexpr typename LogAppInterface::LogTime cgTimeout = 123u;
constexpr typename LogAppInterface::LogTime cgRefreshPeriod = 444;
using LogMessage = nowtech::log::MessageCompact<cgPayloadSize, cgSupportFloatingPoint>;
using LogConverterCustomText = nowtech::log::ConverterCustomText<LogMessage, cgArchitecture64, cgAppendStackBufferSize, cgAppendBasePrefix, cgAlignSigned>;
using LogSenderStdOstream = nowtech::log::SenderStdOstream<LogAppInterface, LogConverterCustomText, cgTransmitBufferSize, cgTimeout>;
using LogQueueStdCircular = nowtech::log::QueueStdCircular<LogMessage, LogAppInterface, cgQueueSize>;
using LogAtomicBuffer = nowtech::log::AtomicBufferOperational<LogAppInterface, AtomicBufferType, cgAtomicBufferExponent, cgAtomicBufferInvalidValue>;
using LogConfig = nowtech::log::Config<cgAllowRegistrationLog, cgMaxTopicCount, cgTaskRepresentation, cgDirectBufferSize, cgRefreshPeriod, cgErrorLevel>;
using Log = nowtech::log::Log<LogQueueStdCircular, LogSenderStdOstream, LogAtomicBuffer, LogConfig>;

void initLog(char const * const aFilename);
void doneLog();

#endif