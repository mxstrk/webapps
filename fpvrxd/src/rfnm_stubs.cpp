// SPDX-License-Identifier: MPL-2.0
// fpvrxd: host-build stand-ins for the librfnm adapters (src/capture_rfnm.cpp, src/tx_rfnm.cpp).
// Compiled only WITHOUT WITH_RFNM (the Makefile swaps this file for the real adapters). Every
// factory refuses, so the daemon reports "no radio" and serves /status, --loopback and --replay.
#include "source.h"

namespace fpvrx {

void *rfnm_device_open(double, std::string &error) {
	error = "built without librfnm";
	return nullptr;
}
void rfnm_device_close(void *) {}
std::string rfnm_device_describe(void *) { return "{}"; }
sample_source *make_rfnm_rx_source(const rfnm_rx_config &, void *) { return nullptr; }
radio_tx *make_rfnm_tx(void *, tx_policy) { return nullptr; }

} // namespace fpvrx
