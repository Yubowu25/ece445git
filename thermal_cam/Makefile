PORT ?= /dev/ttyACM0
FQBN ?= esp32:esp32:esp32c6:CDCOnBoot=cdc,FlashSize=8M,PartitionScheme=default_8MB
ARDUINO_CLI ?= arduino-cli

build:
	$(ARDUINO_CLI) compile --fqbn $(FQBN) --build-path ../.build/esp32c6 .

flash: build
	$(ARDUINO_CLI) upload --fqbn $(FQBN) --input-dir ../.build/esp32c6 --port $(PORT) .

view:
	uv run view.py --port $(PORT) --console

demo:
	python3 view.py --demo

monitor:
	$(ARDUINO_CLI) monitor --port $(PORT) --config baudrate=115200

.PHONY: build flash view demo monitor
