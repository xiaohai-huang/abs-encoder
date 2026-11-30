# PC test build for the encoder firmware logic (C++).
# Run from this directory:  make run   (Linux/macOS, or MinGW on Windows)
# Links App/ logic against the simulated hardware instead of hal_stm32.cpp.
#
# Layout: hal/    PC backend for App/hal.h
#         model/  simulated gear train and MT6701 chips
#         common/ shared helpers for the test binaries and the tools
#         tests/  automated test binaries
#         tools/  interactive console and web GUI

CXX ?= g++
CXXFLAGS = -std=c++11 -fno-exceptions -fno-rtti -fno-threadsafe-statics \
           -Wall -Wextra -g -O0 -I../App -Icommon -Imodel

# Firmware logic shared by every harness.
APP_SRCS = ../App/mt6701.cpp ../App/gear_decode.cpp ../App/i2c_pos.cpp \
           ../App/app_entry.cpp

# Simulated hardware.
SIM_SRCS = hal/hal_sim.cpp model/mt6701_slave_sim.cpp

HEADERS = ../App/hal.h ../App/mt6701.h ../App/gear_decode.h \
          ../App/gear_config.h ../App/i2c_pos.h ../App/app_entry.h \
          common/check.h common/sim_control.h common/sim_util.h \
          model/gear_train_sim.h model/mt6701_slave_sim.h

BIN_ITEST   = build/test-integration
BIN_UNIT    = build/test-gear-decode
BIN_CONSOLE = build/enc-console
BIN_GUI     = build/enc-gui

ifeq ($(OS),Windows_NT)
LDLIBS += -lws2_32
endif

$(BIN_ITEST): tests/test_integration.cpp $(SIM_SRCS) $(APP_SRCS) $(HEADERS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $< $(SIM_SRCS) $(APP_SRCS) -o $@

$(BIN_UNIT): tests/test_gear_decode.cpp ../App/gear_decode.cpp $(HEADERS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $< ../App/gear_decode.cpp -o $@

$(BIN_CONSOLE): tools/console_main.cpp $(SIM_SRCS) $(APP_SRCS) $(HEADERS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $< $(SIM_SRCS) $(APP_SRCS) -o $@

$(BIN_GUI): tools/gui_main.cpp tools/gui_page.h $(SIM_SRCS) $(APP_SRCS) $(HEADERS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $< $(SIM_SRCS) $(APP_SRCS) -o $@ $(LDLIBS)

run: $(BIN_ITEST) $(BIN_UNIT)
	./$(BIN_ITEST)
	./$(BIN_UNIT)

console: $(BIN_CONSOLE)
	./$(BIN_CONSOLE)

gui: $(BIN_GUI)
	./$(BIN_GUI)

clean:
	rm -rf build

.PHONY: run console gui clean
