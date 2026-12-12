SRC := $(wildcard ../src/*.cpp) $(wildcard *.cpp)
DEPS := $(SRC) $(wildcard ../src/*.hpp) $(wildcard *.hpp) $(wildcard stub/*.h stub/driver/*.h)
CXXFLAGS_SIM := -std=gnu++17 -O1 -Wall -Wextra -Istub -I../src -I.

all: ritsumaycan_sim ritsumaycan_sim_hand

# DAMIAO の基板（env:base、ID 211）
ritsumaycan_sim: $(DEPS)
	$(CXX) $(CXXFLAGS_SIM) $(SRC) -pthread -o $@

# 手先の基板（env:hand、ID 212）
ritsumaycan_sim_hand: $(DEPS)
	$(CXX) $(CXXFLAGS_SIM) -DRITSUMAYCAN_HAND $(SRC) -pthread -o $@

clean:
	rm -f ritsumaycan_sim ritsumaycan_sim_hand
.PHONY: all clean
