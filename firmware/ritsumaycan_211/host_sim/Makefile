SRC := $(wildcard ../src/*.cpp) $(wildcard *.cpp)
DEPS := $(SRC) $(wildcard ../src/*.hpp) $(wildcard *.hpp) $(wildcard stub/*.h stub/driver/*.h)
CXXFLAGS_SIM := -std=gnu++17 -O1 -Wall -Wextra -Istub -I../src -I.

all: ritsumaycan_sim ritsumaycan_sim_hand ritsumaycan_sim_one

# DAMIAO の基板（env:base、ID 211）
ritsumaycan_sim: $(DEPS)
	$(CXX) $(CXXFLAGS_SIM) $(SRC) -pthread -o $@

# 手先の基板（env:hand、ID 212）
ritsumaycan_sim_hand: $(DEPS)
	$(CXX) $(CXXFLAGS_SIM) -DRITSUMAYCAN_HAND $(SRC) -pthread -o $@

# 1枚で全部（env:one、ID 212 に CAN も入れる）。基板が壊れた時に1枚へ寄せるためのビルド
ritsumaycan_sim_one: $(DEPS)
	$(CXX) $(CXXFLAGS_SIM) -DRITSUMAYCAN_ONE $(SRC) -pthread -o $@

clean:
	rm -f ritsumaycan_sim ritsumaycan_sim_hand ritsumaycan_sim_one
.PHONY: all clean
