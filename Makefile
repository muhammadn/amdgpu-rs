# SPDX-License-Identifier: GPL-2.0
# Out-of-tree build. Needs a kernel tree built with CONFIG_RUST=y, e.g.
#   make KDIR=/usr/src/linux-7.3.7
KDIR ?= /lib/modules/$(shell uname -r)/build
obj-m += amdgpu_rs.o

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules
clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
