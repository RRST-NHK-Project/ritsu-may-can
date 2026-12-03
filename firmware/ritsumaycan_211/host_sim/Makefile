SRC := $(wildcard ../src/*.cpp) $(wildcard *.cpp)
ritsumaycan_sim: $(SRC) $(wildcard ../src/*.hpp) $(wildcard *.hpp) $(wildcard stub/*.h stub/driver/*.h)
	$(CXX) -std=gnu++17 -O1 -Wall -Wextra -Istub -I../src -I. $(SRC) -pthread -o $@

clean:
	rm -f ritsumaycan_sim
.PHONY: clean
