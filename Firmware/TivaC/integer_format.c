#define _DEFAULT_SOURCE 1
/* Full Newlib integer-only formatting for Studio. */
#include <stdio.h>
#include <stdarg.h>
#include <stddef.h>

int __wrap_printf(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    int result = vfiprintf(stdout, format, args);
    va_end(args);
    return result;
}

int __wrap_snprintf(char *buffer, size_t size,
                    const char *format, ...)
{
    va_list args;
    va_start(args, format);
    int result = vsniprintf(buffer, size, format, args);
    va_end(args);
    return result;
}
