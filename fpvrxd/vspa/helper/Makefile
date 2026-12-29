# SPDX-License-Identifier: GPL-2.0
#
# fpv_vspa.ko, cross-built for the RFNM Blue board kernel (6.6.36-rt35, PREEMPT_RT, CONFIG_MODVERSIONS=y).
#
#   make KDIR=... DEPLOYED=...   -> fpv_vspa.ko (+ modinfo / __versions check against the deployed modules)
#
# KDIR:     a built rfnm/imx8mp-kernel rfnm_6.6.36 tree whose version equals the board's (see uname -r there).
# DEPLOYED: a folder with copies of the board's own la9310rfnm.ko and la9310shiva.ko; the CRCs of the three GPL
#           exports this module calls are read out of them (ko_symvers.py).

ifeq ($(KERNELRELEASE),)
ifneq ($(MAKECMDGOALS),clean)
$(if $(KDIR),,$(error set KDIR (built board kernel tree)))
$(if $(DEPLOYED),,$(error set DEPLOYED (folder with the board's la9310rfnm.ko and la9310shiva.ko)))
endif
endif
CROSS_COMPILE ?= aarch64-linux-gnu-
O_SYMVERS = $(CURDIR)/la9310.symvers

obj-m := fpv_vspa.o

ifneq ($(KERNELRELEASE),)
# kbuild pass: nothing else
else
all: $(O_SYMVERS)
	$(MAKE) -C $(KDIR) M=$(CURDIR) ARCH=arm64 CROSS_COMPILE=$(CROSS_COMPILE) \
	    KBUILD_EXTRA_SYMBOLS=$(O_SYMVERS) modules
	@md5sum $(DEPLOYED)/la9310rfnm.ko $(DEPLOYED)/la9310shiva.ko
	@modinfo -F vermagic fpv_vspa.ko | sed 's/^/vermagic fpv_vspa.ko:   /'
	@modinfo -F vermagic $(DEPLOYED)/la9310rfnm.ko | sed 's/^/vermagic la9310rfnm.ko: /'
	@python3 check_versions.py fpv_vspa.ko $(KDIR)/Module.symvers $(O_SYMVERS)

$(O_SYMVERS): ko_symvers.py
	python3 ko_symvers.py $@ $(DEPLOYED)/la9310rfnm.ko:rfnm_vspa_kernel_swap \
	    $(DEPLOYED)/la9310shiva.ko:rfnm_vspa_registry_has $(DEPLOYED)/la9310shiva.ko:rfnm_vspa_running_has

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) ARCH=arm64 CROSS_COMPILE=$(CROSS_COMPILE) clean
endif
