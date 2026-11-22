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
	/* the firmware handed the AP's group key message 1 to the host */
	bool gtk_msg_to_host;
};

/* time awake after a WoW wakeup */
#define ATH10K_WOW_WAKE_MS 2000
#define ATH10K_WOW_GTK_WAKE_MS 5000

/* router advertisement rate limit of the vendor driver (gRArateLimitInterval) */
#define ATH10K_WOW_RA_INTERVAL_S 60

#ifdef CONFIG_PM

int ath10k_wow_init(struct ath10k *ar);
int ath10k_wow_op_suspend(struct ieee80211_hw *hw,
			  struct cfg80211_wowlan *wowlan);
int ath10k_wow_op_resume(struct ieee80211_hw *hw);
void ath10k_wow_op_set_wakeup(struct ieee80211_hw *hw, bool enabled);
void ath10k_wow_op_set_rekey_data(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct cfg80211_gtk_rekey_data *data);
int ath10k_sched_scan_start(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			    struct cfg80211_sched_scan_request *req,
			    struct ieee80211_scan_ies *ies);
int ath10k_sched_scan_stop(struct ieee80211_hw *hw, struct ieee80211_vif *vif);

#else

static inline int ath10k_wow_init(struct ath10k *ar)
{
	return 0;
}

#endif /* CONFIG_PM */
#endif /* _WOW_H_ */
