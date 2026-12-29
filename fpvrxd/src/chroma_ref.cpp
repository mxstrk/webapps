// SPDX-License-Identifier: MPL-2.0
// fpvrxd: the bit-exact host model of the VSPA chroma kernel (vspa/kernels/chroma/src/fpv_chroma_ref.c,
// C, normative) built into the daemon for the selftest's format-2 records. Compiled with
// -ffp-contract=off (Makefile): an FMA would change the words.
#include <cmath>
#include <cstdint>
#include <cstring>
extern "C" {
#include "../vspa/kernels/chroma/src/fpv_chroma_ref.c"
}
