PORT ?= /dev/cu.usbmodemYOUR_PORT
TRANSPORT ?= usb
ARDUINO_CLI ?= arduino-cli
ifeq ($(TRANSPORT),usb)
CDC = cdc
else ifeq ($(TRANSPORT),uart)
CDC = default
else
$(error TRANSPORT must be usb or uart)
endif
FQBN = esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=$(CDC),FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=disabled
BUILD_PATH = ../.build/pcb-board-test-$(TRANSPORT)
build:
	$(ARDUINO_CLI) compile --fqbn $(FQBN) --build-path $(BUILD_PATH) .
flash: build
	$(ARDUINO_CLI) upload --fqbn $(FQBN) --input-dir $(BUILD_PATH) --port $(PORT) .
.PHONY: build flash
