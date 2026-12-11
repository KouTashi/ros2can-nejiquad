/* サーボ電源の電圧監視(A0)。config.h の VSERVO_MONITOR_ENABLE が 0 なら常に 0 を返す */
#ifndef NEJIQUAD_VMON_H_
#define NEJIQUAD_VMON_H_

#include <stdint.h>

int vmon_init(void);

/* サーボ電源電圧 [mV](移動平均済み)。無効または読み出し失敗なら 0 */
int32_t vmon_read_mv(void);

#endif /* NEJIQUAD_VMON_H_ */
