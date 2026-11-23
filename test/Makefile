CXX = g++
CXXFLAGS = -std=c++17 -Wall -Wextra -g $(shell pkg-config --cflags opencv4)
LIBS = $(shell pkg-config --libs opencv4)
TARGETS = test_hotspot test_ir_sim

DE_COMMON = ../src/de_common
DE_SIM_OBJS = $(DE_COMMON)/de_sim/de_sensor_driver_base.o \
	$(DE_COMMON)/de_sim/de_sim_context.o \
	$(DE_COMMON)/de_sim/de_sim_feed.o \
	$(DE_COMMON)/de_sim/de_truth_writer.o \
	$(DE_COMMON)/helpers/helpers.o

.PHONY: all clean test

all: $(TARGETS)

test_hotspot: test_hotspot.cpp ../src/ir_camera/hotspot_detector.hpp
	$(CXX) $(CXXFLAGS) -o $@ test_hotspot.cpp $(LIBS)

test_ir_sim: test_ir_sim.cpp ../src/ir_camera/ir_camera_sim.o $(DE_SIM_OBJS)
	$(CXX) $(CXXFLAGS) -o $@ test_ir_sim.cpp ../src/ir_camera/ir_camera_sim.o $(DE_SIM_OBJS) $(LIBS)

../src/ir_camera/ir_camera_sim.o: ../src/ir_camera/ir_camera_sim.cpp ../src/ir_camera/ir_camera_sim.hpp ../src/ir_camera/thermal_source.hpp
	$(CXX) $(CXXFLAGS) -DDE_SIM_BUILD=1 -c $< -o $@

$(DE_COMMON)/de_sim/%.o: $(DE_COMMON)/de_sim/%.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(DE_COMMON)/helpers/helpers.o: $(DE_COMMON)/helpers/helpers.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

test: $(TARGETS)
	./test_hotspot
	./test_ir_sim

clean:
	rm -f $(TARGETS) ../src/ir_camera/ir_camera_sim.o $(DE_SIM_OBJS)
