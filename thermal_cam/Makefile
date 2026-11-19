PORT ?= /dev/ttyUSB0
BOARD ?= s3
TRANSPORT ?= uart
ARDUINO_CLI ?= arduino-cli
ifeq ($(BOARD),s3)
ifeq ($(TRANSPORT),usb)
CDC = cdc
else ifeq ($(TRANSPORT),uart)
CDC = default
else
$(error TRANSPORT must be uart or usb)
endif
FQBN ?= esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=$(CDC),FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=disabled
else ifeq ($(BOARD),c6)
FQBN ?= esp32:esp32:esp32c6:CDCOnBoot=cdc,FlashSize=8M,PartitionScheme=default_8MB
else
$(error BOARD must be s3 or c6)
endif
BUILD_PATH = ../.build/$(BOARD)-$(TRANSPORT)

build:
	$(ARDUINO_CLI) compile --fqbn $(FQBN) --build-path $(BUILD_PATH) .

flash: build
	$(ARDUINO_CLI) upload --fqbn $(FQBN) --input-dir $(BUILD_PATH) --port $(PORT) .

view:
	uv run view.py --port $(PORT) --baud $(if $(filter s3,$(BOARD)),921600,115200) --console

demo:
	python3 view.py --demo

monitor:
	$(ARDUINO_CLI) monitor --port $(PORT) --config baudrate=$(if $(filter s3,$(BOARD)),921600,115200)

.PHONY: build flash view demo monitor
