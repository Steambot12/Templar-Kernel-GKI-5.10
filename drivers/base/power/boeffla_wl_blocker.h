/*
 * Author: andip71, 01.09.2017
 *
 * Version 1.2.0
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#define BOEFFLA_WL_BLOCKER_VERSION	"1.2.0"

/*
 * Default block list aligned with v2.0 / commit f728eb8e124e4 while keeping
 * USB (a600000.ssusb), Bluetooth transport (*.qcom,qup_uart,
 * hal_bluetooth_lock, bluetooth_timer, btsdio_wl), Xiaomi TWS/ADSP locks
 * (mi_connect, mi_link, MiSmartHub, qcom_vad*), Qualcomm IPA transfers
 * (IPA_*), and active WLAN/WCNSS RX coex (qcom_rx_wakelock, wlan, WLAN*)
 * unblocked to avoid lockscreen/coex TWS audio crackling and packet stalls.
 * Per-device offenders go in the runtime sysfs 'wakelock_blocker' node.
 */
/*
 * Do NOT add rmnet_ipa0 (or the IPA_* clients) here. rmnet_ipa0 is the
 * modem/IPA data netdev wakeup source (ipa_modem.c: IPA_NETDEV_NAME), not
 * an idle wakelock: blocking it stalls mobile data and leaves apps such as
 * Telegram stuck on "connecting". The earlier "%d" template only looked
 * harmless because it never matched the real name.
 */
#define LIST_WL_DEFAULT \
	"DIAG_WS;RMNET_DFC;RMNET_SHS;rmnet_ctl;" \
	"ccmni_md1;wlan_extscan_wl;wlan_pno_wl"
/*
 * fpc_ttw_wl (fingerprint touch-to-wake) was added here to silence pocket
 * wakes, but it breaks the primary screen-off wake path on in-display
 * fingerprint devices: the FPC sensor is the T2W sensor, and the blocker
 * kills its activation, so the first tap on an off screen does not
 * register. Pocket-wake complaints get it via the runtime
 * 'wakelock_blocker' sysfs node instead.
 */

#define LENGTH_LIST_WL				1024
/* Both lists are sysfs-writable, so both get the full capacity. Deriving this
 * from strlen(LIST_WL_DEFAULT) is not a constant expression and capped any
 * replacement at the compiled default's length. */
#define LENGTH_LIST_WL_DEFAULT			LENGTH_LIST_WL
/* ";default;user;" -- three delimiters plus the terminator. */
#define LENGTH_LIST_WL_SEARCH			(LENGTH_LIST_WL_DEFAULT + LENGTH_LIST_WL + 4)

struct wl_search_buf {
	struct rcu_head rcu;
	bool dynamic;
	char buf[];
};

extern struct wl_search_buf __rcu *wl_blocker_search;
extern bool wl_blocker_active;
extern bool wl_blocker_debug;
