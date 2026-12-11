#include "vmon.h"

#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>

#include "config.h"

#if VSERVO_MONITOR_ENABLE

static const struct adc_dt_spec adc_chan = ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 0);
static int32_t filtered_mv = -1;

int vmon_init(void)
{
	if (!adc_is_ready_dt(&adc_chan)) {
		return -ENODEV;
	}
	return adc_channel_setup_dt(&adc_chan);
}

int32_t vmon_read_mv(void)
{
	int16_t raw;
	int32_t mv;
	struct adc_sequence seq = {
		.buffer = &raw,
		.buffer_size = sizeof(raw),
	};

	if (adc_sequence_init_dt(&adc_chan, &seq) < 0 || adc_read_dt(&adc_chan, &seq) < 0) {
		return 0;
	}
	mv = raw;
	if (adc_raw_to_millivolts_dt(&adc_chan, &mv) < 0) {
		return 0;
	}
	mv = mv * VSERVO_DIVIDER_NUM / VSERVO_DIVIDER_DEN;
	/* サーボの突入電流によるリプルで低電圧フラグがばたつかないよう 1/8 の移動平均 */
	filtered_mv = (filtered_mv < 0) ? mv : filtered_mv + (mv - filtered_mv) / 8;
	return filtered_mv;
}

#else

int vmon_init(void)
{
	return 0;
}

int32_t vmon_read_mv(void)
{
	return 0;
}

#endif
