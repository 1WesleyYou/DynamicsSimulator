#!/bin/sh

./output_ctrl.sh 1 100 0
./output_ctrl.sh 2 100 0
./output_ctrl.sh 3 100 0

cansend can0 110#00007A4400007A44
cansend can0 111#00007A4400000000

