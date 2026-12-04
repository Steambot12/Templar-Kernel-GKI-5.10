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
 * Default block list. Only modem diagnostic, USB-controller and vendor
 * telemetry locks are listed; none of them is on the audio path.
 *
 * DIAG_WS       : modem diagnostic idle poll
 * a600000.ssusb : USB controller idle wakeup
 * AnalyticsCore;CloudService;FindDevice : Xiaomi background telemetry/sync
 *
 * Do NOT add Bluetooth or audio transport locks here. The blocker is active
 * by default since 5.10.275, and suppressing qup_uart / hal_bluetooth_lock /
 * bluetooth_timer / btsdio_wl / qcom_vad underruns the A2DP/SCO stream while
 * the screen is off. Mi Connect/Mi Link and the Mi ecosystem locks are also
 * excluded because they carry the Xiaomi TWS connection. The runtime sysfs
 * 'wakelock_blocker' node follows the same rule: never add a BT/audio lock.
 * Other per-device offenders go there instead.
 */
#define LIST_WL_DEFAULT \
	"DIAG_WS;" \
	"a600000.ssusb;" \
	"AnalyticsCore;CloudService;FindDevice"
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
