// Linker wrappers required by the ESP-IDF / Arduino build flags
// (-Wl,--wrap=log_printf). The ESP-IDF ESP32S3 ROM patch provides
// __wrap_longjmp, but the log_printf wrapper must be supplied by the sketch.
#include <stdarg.h>
#include <stdio.h>

extern "C" void __wrap_log_printf(const char *format, ...) {
  va_list args;
  va_start(args, format);
  vprintf(format, args);
  va_end(args);
}
