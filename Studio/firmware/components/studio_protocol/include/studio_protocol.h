#pragma once

#include <stdbool.h>
#include <stdint.h>
void studio_dispatch(const char *line);
bool studio_dispatch_finalization_status(const char *line);
void studio_set_realtime_output(bool (*enqueue)(const char *));
void studio_set_observation_output(bool (*enqueue_optional)(const char *));
/* Optional cooperative output; call only after pending commands. */
void studio_observation_poll(void);

/* Optional target-specific protocol extension. Called on the CAN owner,
 * outside live mode, with the verb length and the arguments after request ID. */
void studio_set_acquisition_handler(bool (*handler)(const char *, unsigned, uint32_t, const char *));
