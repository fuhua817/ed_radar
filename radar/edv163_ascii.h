#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "ed_common.h"

typedef struct edv163_ascii edv163_ascii_t;

typedef struct {
	uint8_t  channel;
	uint16_t min_motion_dist;
	uint16_t max_motion_dist;
	int8_t   min_motion_angle;
	int8_t   max_motion_angle;
	uint16_t min_presence_dist;
	uint16_t max_presence_dist;
	int8_t   min_presence_angle;
	int8_t   max_presence_angle;
} edv163_ascii_channel_range_t;

edv163_ascii_t *edv163_ascii_init(void);
void edv163_ascii_deinit(edv163_ascii_t *self);

ed_err_t edv163_ascii_data_handle(edv163_ascii_t *self);
uint8_t edv163_ascii_get_delay_presence(edv163_ascii_t *self);
ed_err_t edv163_ascii_get_module_info(edv163_ascii_t *self);

ed_err_t edv163_ascii_set_detect_distance(edv163_ascii_t *self, uint16_t distance_mm);
ed_err_t edv163_ascii_set_azimuth(edv163_ascii_t *self, uint8_t degree);
ed_err_t edv163_ascii_set_elevation(edv163_ascii_t *self, uint8_t degree);
ed_err_t edv163_ascii_set_detect_delay_time(edv163_ascii_t *self, uint16_t delay_seconds);
ed_err_t edv163_ascii_set_output_polarity(edv163_ascii_t *self, uint8_t op);

ed_err_t edv163_ascii_set_detect_distance_compat(edv163_ascii_t *self, edv163_ascii_channel_range_t channel_data);
ed_err_t edv163_ascii_set_sensitivity_motion(edv163_ascii_t *self, uint8_t door, uint8_t *sensitivity, uint8_t channel_num);
ed_err_t edv163_ascii_set_sensitivity_presence(edv163_ascii_t *self, uint8_t door, uint8_t *sensitivity, uint8_t channel_num);
ed_err_t edv163_ascii_set_radar_onoff(edv163_ascii_t *self, uint8_t onoff);
ed_err_t edv163_ascii_factory_reset(edv163_ascii_t *self);

#ifdef __cplusplus
}
#endif
