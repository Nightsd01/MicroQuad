#pragma once

// Mock logger for native unit tests — swallows all firmware log calls so the
// filter sources can be compiled and run on the host without ESP-IDF.

#define LOG_ERROR(format, ...) ((void)0)
#define LOG_WARN(format, ...) ((void)0)
#define LOG_INFO(format, ...) ((void)0)
#define LOG_DEBUG(format, ...) ((void)0)
#define LOG_VERBOSE(format, ...) ((void)0)
#define LOG_CONSOLE(format, ...) ((void)0)

#define LOG_ERROR_ASYNC_ON_MAIN(format, ...) ((void)0)
#define LOG_WARN_ASYNC_ON_MAIN(format, ...) ((void)0)
#define LOG_INFO_ASYNC_ON_MAIN(format, ...) ((void)0)
#define LOG_DEBUG_ASYNC_ON_MAIN(format, ...) ((void)0)
#define LOG_VERBOSE_ASYNC_ON_MAIN(format, ...) ((void)0)
#define LOG_CONSOLE_ASYNC_ON_MAIN(format, ...) ((void)0)

#define LOG_ERROR_PERIODIC_MILLIS(intervalMillis, format, ...) ((void)0)
#define LOG_WARN_PERIODIC_MILLIS(intervalMillis, format, ...) ((void)0)
#define LOG_INFO_PERIODIC_MILLIS(intervalMillis, format, ...) ((void)0)
#define LOG_DEBUG_PERIODIC_MILLIS(intervalMillis, format, ...) ((void)0)
#define LOG_VERBOSE_PERIODIC_MILLIS(intervalMillis, format, ...) ((void)0)
#define LOG_CONSOLE_PERIODIC_MILLIS(intervalMillis, format, ...) ((void)0)
