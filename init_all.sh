#!/bin/bash

./can_init.sh

echo 0 > /sys/class/pwm/pwmchip0/export
echo 1 > /sys/class/pwm/pwmchip0/pwm0/enable
echo 25000000 > /sys/class/pwm/pwmchip0/pwm0/period
echo "normal" > /sys/class/pwm/pwmchip0/pwm0/polarity
echo 0 > /sys/class/pwm/pwmchip0/pwm0/duty_cycle

echo 0 > /sys/class/pwm/pwmchip1/export
echo 1 > /sys/class/pwm/pwmchip1/pwm0/enable
echo 25000000 > /sys/class/pwm/pwmchip1/pwm0/period
echo "normal" > /sys/class/pwm/pwmchip1/pwm0/polarity
echo 0 > /sys/class/pwm/pwmchip1/pwm0/duty_cycle

echo 0 > /sys/class/pwm/pwmchip4/export
echo 1 > /sys/class/pwm/pwmchip4/pwm0/enable
echo 25000000 > /sys/class/pwm/pwmchip4/pwm0/period
echo "normal" > /sys/class/pwm/pwmchip4/pwm0/polarity
echo 0 > /sys/class/pwm/pwmchip4/pwm0/duty_cycle

cd gpio_ctrl

./reset_gpio40.sh
./reset_gpio45.sh
./reset_gpio133.sh
./reset_gpio52.sh
./reset_gpio39.sh

echo 
