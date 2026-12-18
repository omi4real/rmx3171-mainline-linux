/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MT6358_ACCDET_H_
#define _MT6358_ACCDET_H_

#include <linux/errno.h>

struct snd_soc_component;
struct snd_soc_jack;

#if IS_REACHABLE(CONFIG_SND_SOC_MT6358_ACCDET)
int mt6358_accdet_enable_jack_detect(struct snd_soc_component *component,
				     struct snd_soc_jack *jack);
#else
static inline int
mt6358_accdet_enable_jack_detect(struct snd_soc_component *component,
				 struct snd_soc_jack *jack)
{
	return -ENODEV;
}
#endif

#endif /* _MT6358_ACCDET_H_ */
