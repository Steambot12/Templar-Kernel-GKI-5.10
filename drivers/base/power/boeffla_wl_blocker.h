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
 * Default block list aligned with v2.0 / commit 3ee5d8b8bd71 ("power:
 * wl_blocker: use strcpy() in init") while keeping USB (a600000.ssusb),
 * Bluetooth transport (*.qcom,qup_uart, hal_bluetooth_lock, bluetooth_timer,
 * btsdio_wl), and Xiaomi TWS/ADSP locks (mi_connect, mi_link, MiSmartHub,
 * qcom_vad*) unblocked for glitch-free lockscreen TWS playback.
 * Per-device offenders go in the runtime sysfs 'wakelock_blocker' node.
 */
#define LIST_WL_DEFAULT \
	"qcom_rx_wakelock;IPA_CLIENT_APPS_WAN_COAL_CONS;" \
	"IPA_CLIENT_APPS_WAN_LOW_LAT_CONS;IPA_CLIENT_APPS_LAN_CONS;" \
	"IPA_WS;DIAG_WS;RMNET_DFC;RMNET_SHS;rmnet_ctl;rmnet_ipa%d;" \
	"WLAN timeout;WLAN Timer;ccmni_md1;wlan"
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
