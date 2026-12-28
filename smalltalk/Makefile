# Crawler's boards in Smalltalk: make test, make flash
# This needs MicroSmalltalk and robot-common, beside Crawler's folder.
MST ?= $(abspath ../../MicroSmalltalk)
COMMON = ../../robot-common/smalltalk
MSTC = $(MST)/build/mstc
BASE = $(MST)/build/base.img
TEST = $(filter-out %/Main.st,$(wildcard stm32f405/*.st)) $(COMMON)/bioloid/BioloidDevice.st $(COMMON)/bioloid/BioloidPacket.st \
       ../../robot-common/tests/bioloid/Line.st $(wildcard tests/*.st)
export MST

test: tools
	@$(MSTC) -b $(BASE) -o build/crawler.img stm32f405 > /dev/null
	@$(MSTC) -b $(BASE) -o build/crawler_test.img $(sort $(TEST)) > /dev/null
	@python3 tests/test_crawler.py
# Only the table and the application; the firmware is made in MicroSmalltalk.
flash: tools
	@$(MAKE) -s -C $(MST)/ports/stm32 flash-device DEVICE=$(abspath stm32f405)
tools:
	@$(MAKE) -s -C $(MST) build/mst build/mstc $(BASE:$(MST)/%=%)
	@mkdir -p build
clean:
	rm -rf build
.PHONY: test flash tools clean
