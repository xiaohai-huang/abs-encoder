# PC test build for the encoder firmware logic (C++).
# Run from this directory:  make run   (Linux/macOS, or MinGW on Windows)
# Links App/ logic against the simulated hardware instead of hal_stm32.cpp.

CXX ?= g++
CXXFLAGS = -std=c++11 -fno-exceptions -fno-rtti -fno-threadsafe-statics \
           -Wall -Wextra -g -O0 -I../App

# Firmware logic shared by every harness.
APP_SRCS = ../App/mt6701.cpp ../App/gear_decode.cpp ../App/i2c_pos.cpp \
           ../App/app_entry.cpp

# Simulated hardware.
SIM_SRCS = hal_sim.cpp mt6701_slave_sim.cpp

HEADERS = ../App/hal.h ../App/mt6701.h ../App/gear_decode.h \
          ../App/gear_config.h ../App/i2c_pos.h ../App/app_entry.h \
          mt6701_slave_sim.h gear_train_sim.h sim_util.h

BIN       = build/enc-sim
BIN_UNIT  = build/test-gear-decode
BIN_SHELL = build/enc-shell
BIN_GUI   = build/enc-gui

ifeq ($(OS),Windows_NT)
LDLIBS += -lws2_32
endif

$(BIN): sim_main.cpp $(SIM_SRCS) $(APP_SRCS) $(HEADERS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) sim_main.cpp $(SIM_SRCS) $(APP_SRCS) -o $@

$(BIN_UNIT): test_gear_decode.cpp ../App/gear_decode.cpp $(HEADERS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) test_gear_decode.cpp ../App/gear_decode.cpp -o $@

$(BIN_SHELL): interactive_main.cpp $(SIM_SRCS) $(APP_SRCS) $(HEADERS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) interactive_main.cpp $(SIM_SRCS) $(APP_SRCS) -o $@

$(BIN_GUI): gui_main.cpp $(SIM_SRCS) $(APP_SRCS) $(HEADERS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) gui_main.cpp $(SIM_SRCS) $(APP_SRCS) -o $@ $(LDLIBS)

run: $(BIN) $(BIN_UNIT)
	./$(BIN)
	./$(BIN_UNIT)

interactive: $(BIN_SHELL)
	./$(BIN_SHELL)

gui: $(BIN_GUI)
	./$(BIN_GUI)

clean:
	rm -rf build

.PHONY: run interactive gui clean
