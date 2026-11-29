#pragma once

#ifndef VIBEMELT_RADIO_CHANNELS
#define VIBEMELT_RADIO_CHANNELS 8
#endif

static_assert(VIBEMELT_RADIO_CHANNELS == 6 || VIBEMELT_RADIO_CHANNELS == 8,
              "VIBEMELT_RADIO_CHANNELS must be 6 or 8");
const int NUM_CHANNELS = VIBEMELT_RADIO_CHANNELS;
constexpr bool SIX_CHANNEL_RADIO = NUM_CHANNELS == 6;

const int CH_TRANSLATE_LR = 1;  // right stick X: field left/right translation
const int CH_TRANSLATE_FB = 2;  // right stick Y: field forward/back translation
const int CH_SPIN_THROTTLE = 3;
const int CH_HEADING_YAW = 4;   // left stick X: rotate the drive-heading frame
const int CH_SPIN_DIR = 5;      // eight-channel layout only
const int CH_WIFI_MODE = 6;
const int CH_CONFIG_MODE = SIX_CHANNEL_RADIO ? 5 : 7;
const int CH_CONFIG_SAVE = SIX_CHANNEL_RADIO ? 6 : 8;
