KDIR=/lib/modules/$(shell uname -r)/build
KBUILD=$(MAKE) -C $(KDIR) M=$(PWD)

obj-m := dxgrab.o

default:
	$(KBUILD) modules

%.s: %.c
	$(KBUILD) $@

clean:
	$(KBUILD) clean

.PHONY: default clean
