#ifndef DFPLAYER_H
#define DFPLAYER_H

#include "common_def.h"
#include <stdint.h>

uint32_t dfplayer_init(void);
void dfplayer_set_volume(uint8_t vol);
void dfplayer_play_track(uint8_t track);
void dfplayer_stop(void);

#endif