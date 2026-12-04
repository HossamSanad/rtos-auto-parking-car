# Host simulation of both sketches. See ../README.md.
#   make run     build and run every scenario
#   make clean   remove build output
CXX      = g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -O1 -pthread
BUILD    ?= ./build
INCLUDES := -Ishim -I. -I../../firmware/lib/logic
COMMON   := shim/sim.cpp
DEPS     := $(wildcard shim/*.h shim/*.cpp shim/util/*.h *.h) \
            $(wildcard ../../firmware/lib/logic/*.h) \
            $(wildcard ../../firmware/*/*.ino ../../firmware/*/*.h)
PROGRAMS := $(BUILD)/kernel_selftest $(BUILD)/mega_sim $(BUILD)/uno_sim

.PHONY: run clean
run: $(PROGRAMS)
	@fail=0; for p in $(PROGRAMS); do \
	  for s in `$$p`; do $$p $$s || fail=1; done; \
	done; \
	if [ $$fail -eq 0 ]; then echo "ALL SCENARIOS PASSED"; else echo "SOME SCENARIOS FAILED"; exit 1; fi

$(BUILD)/kernel_selftest: kernel_selftest.cpp $(DEPS)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $(INCLUDES) kernel_selftest.cpp $(COMMON) -o $@

# The sketches are .ino files, so the scenario files that include them are
# compiled as C++ explicitly.
$(BUILD)/mega_sim: mega_scenarios.cpp $(DEPS)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $(INCLUDES) mega_scenarios.cpp $(COMMON) -o $@

$(BUILD)/uno_sim: uno_scenarios.cpp $(DEPS)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -DSIM_BOARD_UNO $(INCLUDES) uno_scenarios.cpp $(COMMON) -o $@

clean:
	rm -rf $(BUILD)
