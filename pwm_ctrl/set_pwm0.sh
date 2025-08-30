#!/bin/bash

duty_cycle=$1 # the full duty cycle is 100

# duty_cycle_in_real=$duty_cycle 20000000 / 100

duty_cycle_in_real=$((duty_cycle * 25000000 / 100))

echo -e "$duty_cycle_in_real"

# Validate input

if [[ -z "$duty_cycle" || ! "$duty_cycle" =~ ^[0-9]+$ || "$duty_cycle" -lt 0 || "$duty_cycle" -gt 100 ]]; then
    echo -e "[\033[0;31mERROR\033[0m] Invalid duty cycle value. Please provide a number between 0 and 100."
    exit 1
fi

echo -e "[\033[0;32mINFO\033[0m] Setting PWM0 duty cycle to $duty_cycle_in_real\033[0m"

echo 0 > /sys/class/pwm/pwmchip0/export
echo 25000000 > /sys/class/pwm/pwmchip0/pwm0/period
echo $duty_cycle_in_real > /sys/class/pwm/pwmchip0/pwm0/duty_cycle
echo 1 > /sys/class/pwm/pwmchip0/pwm0/enable

echo -e "[\033[0;32mINFO\033[0m] PWM0 duty cycle set successfully to $duty_cycle_in_real"
