#!/bin/bash
cd "$(dirname "$0")"

#motor/encoder test program (uses the local sockcan.h)
#reads conf.txt from the current directory (a copy is kept here): cd old && ./check
gcc -W -Wall -o check check.c -lpthread
