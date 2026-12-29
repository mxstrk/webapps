/* SPDX-License-Identifier: MPL-2.0 */
/* fpv board image: the hooks the probe's main (vspa/probe/fw/overlay/Sources/_main.c, built with -DFPV_PROBE_HOOKS)
 * calls. Handshake, park on a mailbox word or on the host's park_req, GO re-entry: all the probe's, unchanged. */
#include <stdint.h>
#include "vspa.h"
#include "vcpu.h"
#include "fpv_img.h"

void fpv_hook_init(void) { fpv_img_init(); }
void fpv_hook_poll(void) { (void)fpv_img_poll(); }
void fpv_hook_stop(void) { fpv_img_stop(); }
