PORT ?= /dev/cu.usbmodemYOUR_PORT
TRANSPORT ?= usb
# SKETCH=arm_tracker_coarse_elbow builds the damaged-elbow-servo variant,
# SKETCH=arm_tracker_pretuned the pre-tuned one (no calibration).
SKETCH ?= arm_tracker
ARDUINO_CLI ?= arduino-cli
ifeq ($(TRANSPORT),usb)
CDC = cdc
else ifeq ($(TRANSPORT),uart)
CDC = default
else
$(error TRANSPORT must be usb or uart)
endif
FQBN = esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=$(CDC),FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=disabled
BUILD_PATH = ../.build/$(SKETCH)-$(TRANSPORT)
build:
	$(ARDUINO_CLI) compile --fqbn $(FQBN) --build-path $(BUILD_PATH) ../$(SKETCH)
flash: build
	$(ARDUINO_CLI) upload --fqbn $(FQBN) --input-dir $(BUILD_PATH) --port $(PORT) ../$(SKETCH)
.PHONY: build flash
