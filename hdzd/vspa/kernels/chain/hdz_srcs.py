# SPDX-License-Identifier: MPL-2.0
"""Sources and include dirs of the TRACK chain (hdz_track), used by board/Makefile."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
K = os.path.join(HERE, "..")
SRC, MIC = os.path.join(HERE, "src"), os.path.join(K, "micro", "src")


def chain_srcs(lib):
    """lib = iss.LIB (vendor vspa-lib)"""
    return [os.path.join(SRC, "hdz_chain.c"), os.path.join(SRC, "hdz_au3.c"), os.path.join(SRC, "hdz_perm.sx"),
            os.path.join(SRC, "hdz_stream.sx"), os.path.join(MIC, "hdz_qam16_au.sx"),
            os.path.join(K, "fft", "src", "hdz_fft1024_sc128.sx"),
            os.path.join(lib, "decimator", "src", "decimator_asm.sx"), os.path.join(lib, "mixer", "source", "mixer_asm.sx"),
            os.path.join(lib, "vector", "source", "csp_chf_rcpv_asm.sx"), os.path.join(lib, "atan", "src", "atan_asm.sx"),
            os.path.join(lib, "atan", "src", "atan_alloc.c")]


def chain_includes(lib):
    return [SRC, MIC, os.path.join(K, "common"), os.path.join(lib, "atan", "include")]
