// SPDX-License-Identifier: MPL-2.0
// fpvrxd: live line_source on the VSPA image's record ring in host memory (vspa/common/fpv_rec.h,
// iqflood + 0x4000000 = 0x9a400000 on the RFNM Blue), read through /dev/mem. Host memory only: nothing here reads
// the VSPA over PCIe (PCIe polling starves the running image).
//
// Ring contract as the image implements it (vspa/image/src/fpv_img.c rec_emit / head_post):
//   - a record goes to slot seq & (slots - 1); seq counts EVERY record, also those the image dropped;
//   - head.prod counts the records written, head.lost the dropped ones; a head is only posted while no
//     slot write is in flight, so prod + lost is exactly the next seq and every slot below it is final.
//     The two words share one aligned 64-bit word: one load reads a consistent pair.
// So the reader walks seq up to prod + lost. A slot that still shows an older seq was dropped by the
// image, a newer one means that the reader was lapped.
#pragma once

#include "line_source.h"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstring>
#ifdef __aarch64__
#include <arm_neon.h>
#endif

namespace fpvrx {

static_assert(sizeof(fpv_ring_head) == 64, "fpv_ring_head is 64 B");
static_assert(offsetof(fpv_ring_head, prod) % 8 == 0 && offsetof(fpv_ring_head, lost) == offsetof(fpv_ring_head, prod) + 4, "prod/lost pair");

constexpr uint64_t FPV_RING_PHYS = 0x9a400000ull;   // host: iqflood 0x96400000 + 0x4000000
constexpr size_t FPV_RING_MAP = 0x800000;           // up to the TX loop at iqflood + 0x4800000

// The ring is no-map reserved memory: /dev/mem maps it as device memory. Only naturally aligned loads are
// allowed (memcpy may fault) and every load is one bus access, so use the widest one. n = multiple of 16.
inline void ring_copy(void *dst, const volatile uint8_t *src, size_t n) {
#ifdef __aarch64__
	uint8_t *d = static_cast<uint8_t *>(dst);
	const uint8_t *s = const_cast<const uint8_t *>(src);
	for(size_t i = 0; i < n; i += 16) vst1q_u8(d + i, vld1q_u8(s + i));
#else
	uint64_t *d = static_cast<uint64_t *>(dst);
	const volatile uint64_t *s = reinterpret_cast<const volatile uint64_t *>(src);
	for(size_t i = 0; i < n / 8; i++) d[i] = s[i];
#endif
}

// The reader logic without the mapping (the selftest drives it against a ring in plain memory).
class ring_reader {
public:
	enum result { NO_RING, BAD_RING, OK };   // no magic / geometry this build does not know / polled
	uint64_t delivered = 0;
	uint64_t image_lost = 0;    // seqs the image dropped
	uint64_t lapped = 0;        // records overwritten before they were read
	uint64_t restarts = 0;      // new stream in the same ring (seq started over)
	uint32_t format = 0, slots = 0, slot_bytes = 0;

	// one pass: every record up to the current head goes to cb(hdr, payload); n = how many
	template <class CB> result poll(const volatile uint8_t *base, size_t map_bytes, size_t &n, CB &&cb) {
		n = 0;
		const volatile fpv_ring_head *h = reinterpret_cast<const volatile fpv_ring_head *>(base);
		if(h->magic != FPV_RING_MAGIC) {
			attached_ = true;       // a stream that starts from here on is read from its first record
			next_ = 0;
			return NO_RING;
		}
		const uint32_t ver = h->version, sb = h->slot_bytes, sl = h->slots;
		if(!((ver == FPV_RING_VERSION && sb == FPV_REC_BYTES) || (ver == FPV_RING_VERSION2 && sb == FPV_REC2_SLOT)) || sl < 16 || (sl & (sl - 1)) ||
		   FPV_RING_SLOT_OFF + (uint64_t)sl * sb > map_bytes)
			return BAD_RING;
		format = ver;
		slot_bytes = sb;
		slots = sl;
		const uint32_t end = head_end(h);
		std::atomic_thread_fence(std::memory_order_acquire);
		if(!attached_) {            // joined a running (or an old, stopped) stream: no backlog
			attached_ = true;
			next_ = end;
		}
		if((int32_t)(end - next_) < 0) {
			restarts++;
			next_ = 0;
		}
		const uint32_t len = ver == FPV_RING_VERSION ? FPV_REC_BYTES : FPV_REC2_LEN;
		while((int32_t)(end - next_) > 0) {
			// close to being lapped: jump to the middle of the ring instead of racing the writer
			const uint32_t lag = head_end(h) - next_;
			if((int32_t)lag > (int32_t)(sl - GUARD)) {
				const uint32_t skip = std::min(lag - sl / 2, end - next_);
				lapped += skip;
				next_ += skip;
				continue;
			}
			const volatile uint8_t *slot = base + FPV_RING_SLOT_OFF + (size_t)(next_ & (sl - 1)) * sb;
			const volatile uint32_t *seq = reinterpret_cast<const volatile uint32_t *>(slot);
			const int32_t d = (int32_t)(*seq - next_);
			if(d != 0) {
				(d < 0 ? image_lost : lapped)++;
				next_++;
				continue;
			}
			ring_copy(buf_, slot, len);
			std::atomic_thread_fence(std::memory_order_acquire);
			if(*seq != next_) {     // overwritten during the copy
				lapped++;
				next_++;
				continue;
			}
			fpv_rec_hdr hdr;
			memcpy(&hdr, buf_, sizeof hdr);
			next_++;
			if(fpv_rec_fmt(hdr.flags) != ver) continue;   // never in a sane ring; the decoder must not misread it
			cb(static_cast<const fpv_rec_hdr &>(hdr), reinterpret_cast<const uint16_t *>(buf_ + sizeof hdr));
			delivered++;
			n++;
		}
		return OK;
	}

private:
	static constexpr uint32_t GUARD = 8;   // slots the writer may fill between the lag check and the copy (~0.5 ms)
	static uint32_t head_end(const volatile fpv_ring_head *h) {
		const uint64_t v = reinterpret_cast<const volatile uint64_t *>(h)[offsetof(fpv_ring_head, prod) / 8];   // little endian: prod low, lost high
		return (uint32_t)v + (uint32_t)(v >> 32);
	}
	bool attached_ = false;
	uint32_t next_ = 0;
	alignas(64) uint8_t buf_[FPV_REC2_SLOT];
};

struct ring_source_config {
	std::string mem = "/dev/mem";      // --ring-mem FILE: a ring image in a file (tools/ring_sim)
	uint64_t phys = FPV_RING_PHYS;     // offset in mem
	double vfs_hz = 11.52e6;
};
line_source *make_ring_source(const ring_source_config &cfg);

} // namespace fpvrx
