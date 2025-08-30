#!/bin/bash
# Input1: PWM channel number (1, 2, 3)
# Input2: Duty cycle percentage (0-100)
# Input3: Direction (GPIO setup)
# Output: Current duty cycle of the specified PWM channel

channel=$1
duty_cycle=$2
direction=$3 # 0 for input, 1 for output

# Validate input parameters
if [[ -z "$channel" || -z "$duty_cycle" || -z "$direction" ]]; then
    echo "Usage: $0 <channel> <duty_cycle> <direction>"
    cd pwm_ctrl
    ./set_all.sh
    exit 1
fi

if ! [[ "$channel" =~ ^[1-3]$ ]]; then
    echo "Error: Channel must be 1, 2, or 3."
    exit 1
fi

if ! [[ "$duty_cycle" =~ ^[0-9]+$ ]] || [ "$duty_cycle" -lt 0 ] || [ "$duty_cycle" -gt 100 ]; then
    echo "Error: Duty cycle must be an integer between 0 and 100."
    exit 1
fi

if [[ "$direction" != "0" && "$direction" != "1" ]]; then
    echo "Error: Direction must be 0 (input) or 1 (output)."
    exit 1
fi

# PWM channel mapping:
# channel 1 -> /sys/class/pwm/pwmchip0/pwm0
# channel 2 -> /sys/class/pwm/pwmchip1/pwm0
# channel 3 -> /sys/class/pwm/pwmchip4/pwm0
if [ "$channel" -eq 1 ]; then
    ./pwm_ctrl/set_pwm0.sh "$duty_cycle"
elif [ "$channel" -eq 2 ]; then
    ./pwm_ctrl/set_pwm1.sh "$duty_cycle"
elif [ "$channel" -eq 3 ]; then
    ./pwm_ctrl/set_pwm2.sh "$duty_cycle"
fi


# GPIO channel mapping:
# Set the GPIO direction
if [ "$channel" -eq 1 ]; then
    if [ "$direction" -eq 0 ]; then
        ./gpio_ctrl/reset_gpio40.sh
    else
        ./gpio_ctrl/set_gpio40.sh
    fi
elif [ "$channel" -eq 2 ]; then
    if [ "$direction" -eq 0 ]; then
        ./gpio_ctrl/reset_gpio45.sh
    else
        ./gpio_ctrl/set_gpio45.sh
    fi
elif [ "$channel" -eq 3 ]; then
    if [ "$direction" -eq 0 ]; then
        ./gpio_ctrl/reset_gpio133.sh
    else
        ./gpio_ctrl/set_gpio133.sh
    fi
fi

echo -e "[\033[1;32mINFO\033[0m] Setting PWM channel $channel with duty cycle $duty_cycle% and direction $direction"

