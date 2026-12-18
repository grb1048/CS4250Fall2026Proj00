#!/bin/bash

echo stop | sudo tee /sys/class/remoteproc/remoteproc0/state 2>/dev/null || true
sudo duo-pinmux -w B11/IIC1_SDA
sudo duo-pinmux -w B12/IIC1_SCL
sudo duo-pinmux -l | grep -E "B11|B12"
sudo /usr/sbin/i2cdetect -y -r 1

sudo cp /home/debian/script/ProjectThingV2.ino.elf /lib/firmware/ProjectThingV2.ino.elf

STATE_FILE=/sys/class/remoteproc/remoteproc0/state
if [ "$(cat $STATE_FILE)" = "running" ]; then
    echo stop | sudo tee $STATE_FILE > /dev/null
fi

echo ProjectThingV2.ino.elf | sudo tee /sys/class/remoteproc/remoteproc0/firmware
echo start | sudo tee $STATE_FILE > /dev/null

echo stop  | sudo tee $STATE_FILE > /dev/null
echo start | sudo tee $STATE_FILE > /dev/null
