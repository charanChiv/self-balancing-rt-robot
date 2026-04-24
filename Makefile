CXX      := g++
CXXFLAGS := -O2 -Wall -Wextra -pthread -Iinclude
LDFLAGS  := -lpthread -lrt

SRCDIR   := src
BUILDDIR := build

SOURCES  := $(wildcard $(SRCDIR)/*.cpp)
TARGETS  := balance_robot balance_kalman orientation

.PHONY: all clean run_robot run_kalman run_orient

all: $(TARGETS)

balance_robot: $(SRCDIR)/balance_bot.cpp
	$(CXX) $(CXXFLAGS) $< -o $@ $(LDFLAGS)

balance_kalman: $(SRCDIR)/kalman.cpp
	$(CXX) $(CXXFLAGS) $< -o $@ $(LDFLAGS)

orientation: $(SRCDIR)/orien.cpp
	$(CXX) $(CXXFLAGS) $< -o $@ $(LDFLAGS)

clean:
	rm -f $(TARGETS)

run_robot:
	sudo ./balance_robot

run_kalman:
	sudo ./balance_kalman

run_orient:
	./orientation
