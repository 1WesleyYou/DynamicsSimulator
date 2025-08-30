#!/bin/bash
echo 133 > /sys/class/gpio/export
echo "out" > /sys/class/gpio/gpio133/direction
echo 0 > /sys/class/gpio/gpio133/value

