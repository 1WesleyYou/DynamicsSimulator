#!/bin/bash
echo 45 > /sys/class/gpio/export
echo "out" > /sys/class/gpio/gpio45/direction
echo 1 > /sys/class/gpio/gpio45/value
