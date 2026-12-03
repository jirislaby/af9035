#!/bin/bash

set -xe

rmmod dxgrab || :

dmesg -c

modprobe -a videodev videobuf2-common videobuf2-v4l2 videobuf2-vmalloc
insmod dxgrab.ko dyndbg='func dxgrab_print_stats +p' $@
v4l2-ctl --all || :
#cat /dev/video0
dmesg
