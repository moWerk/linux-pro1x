/* SPDX-License-Identifier: ISC */
/*
 * Copyright (c) 2015,2017 Qualcomm Atheros, Inc.
 */
#ifndef _WOW_H_
#define _WOW_H_

struct ath10k_wow {
	u32 max_num_patterns;
	struct completion wakeup_completed;
	struct wiphy_wowlan_support wowlan_support;
	/* vdev whose beacon miss woke the host, or -1 */
	int bmiss_vdev_id;
};

/* How long to keep the system awake after the firmware woke it up. After a
 * deauth or disassoc, wpa_supplicant ignores the AP for 5-10 s before it
 * tries again.
 */
#define ATH10K_WOW_RECONNECT_HOLD_MS	12000
#define ATH10K_WOW_WAKE_HOLD_MS		2000
#define ATH10K_WOW_BMISS_HOLD_MS	3000

#ifdef CONFIG_PM

int ath10k_wow_init(struct ath10k *ar);
int ath10k_wow_op_suspend(struct ieee80211_hw *hw,
			  struct cfg80211_wowlan *wowlan);
int ath10k_wow_op_resume(struct ieee80211_hw *hw);
void ath10k_wow_wakeup_event(struct ath10k *ar, enum wmi_wow_wake_reason reason,
			     u32 vdev_id);
void ath10k_wow_op_set_wakeup(struct ieee80211_hw *hw, bool enabled);

#else

static inline int ath10k_wow_init(struct ath10k *ar)
{
	return 0;
}

static inline void ath10k_wow_wakeup_event(struct ath10k *ar,
					   enum wmi_wow_wake_reason reason,
					   u32 vdev_id)
{
}

#endif /* CONFIG_PM */
#endif /* _WOW_H_ */
