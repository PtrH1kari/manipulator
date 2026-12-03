// Text protocol between Raspberry Pi and Pico (one command per line, '\n' terminated).
// Every command gets exactly one reply line starting with "OK" or "ERR".
// Asynchronous events start with "EV". See README for the full list.
#pragma once
#include <stddef.h>

#define FW_VERSION "1.0"

void protocol_handle_line(char *line);  // parse + execute one command
void protocol_poll_events(void);        // forward motion events to the host
void protocol_feed(const char *buf, size_t n);  // byte stream -> lines (calls handle_line)
