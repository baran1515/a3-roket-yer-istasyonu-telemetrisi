# Host build of the HAL-independent firmware modules (unit tests + test vectors).
# The STM32 target itself is built in STM32CubeIDE (see docs/FIRMWARE.md).
CC     ?= gcc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror -ICore/Inc
BUILD  := build
SRC    := Core/Src/telemetry.c Core/Src/gps_nmea.c Core/Src/telemetry_task.c

.PHONY: test vectors clean
test: $(BUILD)/test_firmware
	./$(BUILD)/test_firmware

vectors: $(BUILD)/gen_vectors
	./$(BUILD)/gen_vectors > $(BUILD)/vectors.txt
	@echo "wrote $(BUILD)/vectors.txt"

$(BUILD):
	mkdir -p $@

$(BUILD)/test_firmware: $(SRC) tests/test_firmware.c | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ -lm

$(BUILD)/gen_vectors: Core/Src/telemetry.c tests/gen_vectors.c | $(BUILD)
	$(CC) $(CFLAGS) $^ -o $@ -lm

clean:
	rm -rf $(BUILD)
