#pragma once
// Stand-in for ESPHome's generated defines; the test build passes its switches with -D.
// The hub's values with an entity (codegen's RATGDO_*_OBSERVED), by bit: the ones a variant can turn off are on
#define RATGDO_OPENINGS_OBSERVED 0
#define RATGDO_PAIRED_TOTAL_OBSERVED 0
#define RATGDO_PAIRED_REMOTES_OBSERVED 0
#define RATGDO_PAIRED_KEYPADS_OBSERVED 0
#define RATGDO_PAIRED_WALL_CONTROLS_OBSERVED 0
#define RATGDO_PAIRED_ACCESSORIES_OBSERVED 0
#define RATGDO_LIGHT_BUTTON_STATE_OBSERVED 0
#define RATGDO_CLOSE_REFUSED_OBSERVED 0
#define RATGDO_LEARN_STATE_OBSERVED 0
#define RATGDO_TTC_STATE_OBSERVED 1
#define RATGDO_MANUALLY_OPERATED_STATE_OBSERVED 0  // no binary sensor: read with dc_manually_operated()
#ifndef RATGDO_TTC_LIMIT_OBSERVED
#define RATGDO_TTC_LIMIT_OBSERVED 2
#endif
#ifndef RATGDO_BATTERY_STATE_OBSERVED
#define RATGDO_BATTERY_STATE_OBSERVED 4
#endif
#ifndef RATGDO_TTC_COUNTDOWN_OBSERVED
#define RATGDO_TTC_COUNTDOWN_OBSERVED 8
#endif
#define RATGDO_OBSERVED_BITS 0  // for the hub's loop(), not built here
