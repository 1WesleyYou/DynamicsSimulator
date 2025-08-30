#!/bin/bash


echo 40 > /sys/class/gpio/export
echo "out" > /sys/class/gpio/gpio40/direction

echo 0 > /sys/class/pwm/pwmchip0/export
echo 25000000 > /sys/class/pwm/pwmchip0/pwm0/period
echo 0 > /sys/class/pwm/pwmchip0/pwm0/duty_cycle
echo "normal" > /sys/class/pwm/pwmchip0/pwm0/polarity
echo 1 > /sys/class/pwm/pwmchip0/pwm0/enable

direction = 0
counter = 0

echo "Starting repeatability test..."

while true
do
    if [[ $direction -eq 0 ]]; then
        echo "setting GPIO 40 high and PWM duty cycle to 100%"
        echo 1 > /sys/class/gpio/gpio40/value
        echo 25000000 > /sys/class/pwm/pwmchip0/pwm0/duty_cycle
        direction=1
        counter=$((counter + 1))
        echo "Counter: $counter"
        sleep 3s
    elif [[ $direction -eq 1 ]]; then
        echo "setting GPIO 40 low and PWM duty cycle to 0%"
        echo 0 > /sys/class/gpio/gpio40/value
        echo 0 > /sys/class/pwm/pwmchip0/pwm0/duty_cycle
        direction=0
        sleep 1.5s
    fi
done

