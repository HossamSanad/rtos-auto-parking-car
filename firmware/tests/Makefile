# Host-side unit tests for the hardware-independent logic.
#   make test    build and run the unit tests, then check the pin map
#   make pins    only check that config.h, the wiring tables, the schematics
#                and the Wokwi diagrams agree (needs python3)
#   make clean   remove build output
CXX      = g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -Wpedantic -Werror -O1
BUILD    ?= ./build
SOURCES  := $(wildcard *.cpp)
HEADERS  := $(wildcard *.h) $(wildcard ../lib/logic/*.h)

.PHONY: test pins clean
test: $(BUILD)/run_tests pins
	$(BUILD)/run_tests

pins:
	python3 ../../docs/tools/check_pins.py

$(BUILD)/run_tests: $(SOURCES) $(HEADERS)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I../lib/logic $(SOURCES) -o $@

clean:
	rm -rf $(BUILD)
