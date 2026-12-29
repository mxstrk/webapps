// SPDX-License-Identifier: MPL-2.0
// ring_sim: plays a record file into a ring image in a file the way the VSPA image fills the host ring
// (slot by seq, then the head; prod = written, lost = dropped, heartbeat), at the records' own pace.
//   ring_sim RECORDS RINGFILE [--seconds S] [--slots N] [--lose N] [--gap S]
// --lose N: drop every Nth record as the image does when its slot write is busy.
// --gap S:  after half of the time stop the stream for S seconds, then start a new one (seq 0, head cleared).
// Reader: fpvrxd --ring 0 --ring-mem RINGFILE
extern "C" {
#include "../vspa/common/fpv_rec.h"
}
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using clk = std::chrono::steady_clock;
static double since(clk::time_point t) { return std::chrono::duration<double>(clk::now() - t).count(); }

int main(int argc, char **argv) {
	if(argc < 3) {
		fprintf(stderr, "usage: ring_sim RECORDS RINGFILE [--seconds S] [--slots N] [--lose N] [--gap S]\n");
		return 2;
	}
	double seconds = 10, gap = 0;
	uint32_t slots = 0, lose = 0;
	for(int i = 3; i + 1 < argc; i += 2) {
		const std::string a = argv[i];
		if(a == "--seconds") seconds = atof(argv[i + 1]);
		else if(a == "--slots") slots = (uint32_t)atoi(argv[i + 1]);
		else if(a == "--lose") lose = (uint32_t)atoi(argv[i + 1]);
		else if(a == "--gap") gap = atof(argv[i + 1]);
		else { fprintf(stderr, "ring_sim: unknown option %s\n", a.c_str()); return 2; }
	}
	FILE *f = fopen(argv[1], "rb");
	if(!f) { perror(argv[1]); return 1; }
	fpv_rec_hdr h;
	if(fread(&h, sizeof h, 1, f) != 1) { fprintf(stderr, "ring_sim: empty file\n"); return 1; }
	const uint32_t fmt = fpv_rec_fmt(h.flags), sb = fmt == 2 ? FPV_REC2_SLOT : FPV_REC_BYTES;
	if(!slots) slots = fmt == 2 ? 2048 : 4096;
	fseeko(f, 0, SEEK_END);
	const size_t nrec = (size_t)ftello(f) / sb;
	std::vector<uint8_t> d(nrec * sb);
	fseeko(f, 0, SEEK_SET);
	if(!nrec || fread(d.data(), sb, nrec, f) != nrec) { fprintf(stderr, "ring_sim: read failed\n"); return 1; }
	fclose(f);
	const size_t map = 0x800000;
	if(FPV_RING_SLOT_OFF + (size_t)slots * sb > map) { fprintf(stderr, "ring_sim: too many slots\n"); return 1; }
	const int fd = open(argv[2], O_RDWR | O_CREAT, 0644);
	if(fd < 0 || ftruncate(fd, map)) { perror(argv[2]); return 1; }
	uint8_t *b = (uint8_t *)mmap(nullptr, map, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	if(b == MAP_FAILED) { perror("mmap"); return 1; }
	uint64_t total = 0, total_lost = 0;
	for(int part = 0; part < (gap > 0 ? 2 : 1); part++) {
		if(part) std::this_thread::sleep_for(std::chrono::duration<double>(gap));
		memset(b, 0, FPV_RING_SLOT_OFF);   // fpv_img.py prep
		for(uint32_t q = 0; q < slots; q++) *(uint32_t *)(b + FPV_RING_SLOT_OFF + (size_t)q * sb) = 0xFFFFFFFFu;
		fpv_ring_head hd;
		memset(&hd, 0, sizeof hd);
		hd.version = fmt;
		hd.slot_bytes = sb;
		hd.slots = slots;
		hd.magic = FPV_RING_MAGIC;
		const auto post = [&] {
			std::atomic_thread_fence(std::memory_order_release);
			volatile uint64_t *o = (volatile uint64_t *)b;
			uint64_t w[8];
			memcpy(w, &hd, 64);
			for(int i = 0; i < 8; i++) o[i] = w[i];
		};
		post();
		uint32_t seq = 0, s_prev = 0;
		double sig = 0;                    // seconds of video played
		const auto t0 = clk::now();
		for(size_t k = 0; since(t0) < (gap > 0 ? seconds / 2 : seconds); k++) {
			const uint8_t *r = &d[(k % nrec) * sb];
			memcpy(&h, r, sizeof h);
			const uint32_t ds = h.s0 - s_prev;
			sig += k % nrec && ds < 11520000u ? ds / 11.52e6 : 64e-6;
			s_prev = h.s0;
			while(sig > since(t0)) std::this_thread::sleep_for(std::chrono::microseconds(200));
			hd.lines++;
			hd.rx_done = (uint32_t)(sig * 180000);
			hd.sync_state = 1 | 8 | 0x10 | 0x20;
			hd.cyc_line_max = 23500;
			if(lose && k % lose == lose - 1) {
				hd.lost++;
				total_lost++;
			} else {
				uint8_t *slot = b + FPV_RING_SLOT_OFF + (size_t)(seq & (slots - 1)) * sb;
				*(volatile uint32_t *)slot = seq;   // the DMA writes front to back
				std::atomic_thread_fence(std::memory_order_release);
				memcpy(slot + 4, r + 4, sb - 4);
				hd.prod++;
				total++;
			}
			seq++;
			post();
		}
	}
	printf("{\"format\":%u,\"slots\":%u,\"written\":%llu,\"lost\":%llu}\n", fmt, slots, (unsigned long long)total, (unsigned long long)total_lost);
	return 0;
}
