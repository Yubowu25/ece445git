PORT ?= /dev/ttyACM0
FQBN  = esp32:esp32:esp32c6:CDCOnBoot=cdc,FlashSize=8M,PartitionScheme=default_8MB

flash:
	arduino-cli compile --fqbn $(FQBN) . && arduino-cli upload --fqbn $(FQBN) --port $(PORT) .

view:
	uv run view.py --port $(PORT)

monitor:
	arduino-cli monitor --port $(PORT) --config baudrate=115200

.PHONY: flash view monitor
