#!/bin/bash
echo 39 > /sys/class/gpio/export
echo "out" > /sys/class/gpio/gpio39/direction
echo 0 > /sys/class/gpio/gpio39/value
