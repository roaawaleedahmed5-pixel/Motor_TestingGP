#pragma once

#include <stdbool.h>
void studio_dispatch(const char *line);
void studio_set_realtime_output(bool (*enqueue)(const char *));
void studio_set_observation_output(bool (*enqueue_optional)(const char *));
/* Optional cooperative output; call only after pending commands. */
void studio_observation_poll(void);
