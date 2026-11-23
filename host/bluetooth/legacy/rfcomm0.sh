#!/bin/bash
# 把 HC-05 绑定到本地串口 /dev/rfcomm0，供 ioctl / GUI / gamepad 使用。
# 参数：rfcomm <dev 0> <MAC> <channel 1>（HC-05 SPP 固定通道 1）。
# 先 release 清掉可能残留的旧绑定，再 bind，避免 "Address already in use"；
# 下面注释的是另一台小车的 MAC，换车时替换。
sudo rfcomm release 0 00:25:04:01:08:3A 1
sudo rfcomm bind 0 00:25:04:01:08:3A 1
#sudo rfcomm release 0 00:25:04:01:07:80 1
#sudo rfcomm bind 0 00:25:04:01:07:80 1
