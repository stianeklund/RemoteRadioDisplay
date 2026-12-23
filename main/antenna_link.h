#pragma once

#include "esp_err.h"
#include <stdint.h>

/**
 * Runs the antenna server connection in its own task. Starting, stopping, reconnecting
 * and sending can each wait for seconds on the network, so callers only state what they
 * want: every function here returns at once and may be called from any task.
 */
esp_err_t antenna_link_init(void);

/** The user's "Enable" switch. The connection runs while enabled and the network is up. */
void antenna_link_set_enabled(bool enabled);

/** Called when an IP address is gained or lost. */
void antenna_link_set_network_up(bool up);

/**
 * Select an antenna (1-8). When it cannot be sent, the last state known from the server is
 * published again so the UI drops its selection, and a reconnection is started if needed.
 * The selection is not kept for later: switching long after the tap could hit a transmission.
 */
void antenna_link_select(uint8_t antenna_id);
