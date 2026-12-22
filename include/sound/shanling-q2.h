/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SOUND_SHANLING_Q2_H
#define _SOUND_SHANLING_Q2_H

#if IS_BUILTIN(CONFIG_SND_SOC_SHANLING_Q2)
int q2_audio_wait_mute_settled(void);
#else
static inline int q2_audio_wait_mute_settled(void)
{
	return 0;
}
#endif

#endif /* _SOUND_SHANLING_Q2_H */
