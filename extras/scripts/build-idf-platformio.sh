#!/bin/sh
set -e

TARGETS=${1:-espidf}
echo "execute for ${TARGETS}"

if [ "$GITHUB_WORKSPACE" != "" ]
then
	# Make sure we are inside the github workspace
	cd $GITHUB_WORKSPACE
fi

# Whatever this script is started from, cd to the top level
ROOT=`git rev-parse --show-toplevel`
cd $ROOT

# install platformio, if needed
if ! command -v pio >/dev/null 2>&1
then
	# Install PlatformIO CLI
	export PATH=$PATH:~/.platformio/penv/bin
	curl -fsSL --retry 8 --retry-delay 3 --retry-all-errors \
		https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py \
		-o get-platformio.py
	python3 get-platformio.py

	# Use automated install from pio run
	# pio platform install "atmelavr"
	# pio platform install "atmelsam"
	# pio platform install "espressif32"
fi

for i in pio_espidf/*
do
	for p in ${TARGETS}
	do
		echo $p: $i
		(cd $i;pio run -s -e $p)
	done
done
