TARGET ?= ch34x_pis

ifeq ($(KERNELRELEASE), )
KERNELDIR := /lib/modules/$(shell uname -r)/build
PWD :=$(shell pwd)
default:
	$(MAKE) -C $(KERNELDIR) M=$(PWD)
clean:
	rm -rf *.mk .tmp_versions Module.symvers *.mod.c *.o *.ko .*.cmd Module.markers modules.order *.a *.mod
load:
	insmod $(TARGET).ko
unload:
	rmmod $(TARGET)
install: default
	insmod $(TARGET).ko || true
	mkdir -p /lib/modules/$(shell uname -r)/kernel/drivers/usb/misc || true
	cp -f ./$(TARGET).ko /lib/modules/$(shell uname -r)/kernel/drivers/usb/misc/ || true
	depmod -a
uninstall:
	rm -rf /lib/modules/$(shell uname -r)/kernel/drivers/usb/misc/$(TARGET).ko || true
	depmod -a
else
	obj-m := $(TARGET).o
endif