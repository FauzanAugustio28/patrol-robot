CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra
SRC      := src/main.cpp src/input.cpp

pc_controller: $(SRC) src/input.h src/udp.h src/protocol.h
	$(CXX) $(CXXFLAGS) $(SRC) -o $@

clean:
	rm -f pc_controller

.PHONY: clean
