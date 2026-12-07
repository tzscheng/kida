#!/bin/bash

#io (the motor/encoder test program `check` is built by old/build.sh)
gcc -W -Wall -shared -o eio.so eio.c -fPIC
