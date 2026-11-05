#pragma once

#include "esp_err.h"
#include "signalbench_display_view.h"

typedef void (*sb_display_snapshot_fn)(sb_display_status_t *status);

// Call once, after BLE control initialization and before starting the FPGA
// stream task. Initializes the shared bus first, then starts a low-priority
// display task. Does not change the configured FPGA pins or drive GPIO26.
// With CONFIG_SIGNALBENCH_DISPLAY_ENABLE disabled this is a no-op.
esp_err_t sb_display_start(sb_display_snapshot_fn snapshot);
