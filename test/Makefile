CXX = g++
CXXFLAGS = -std=c++17 -Wall -Wextra -g $(shell pkg-config --cflags opencv4)
LIBS = $(shell pkg-config --libs opencv4)
TARGETS = test_hotspot test_ir_sim test_thermal_reconnect test_framebus_server test_ir_fusion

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

test_thermal_reconnect: test_thermal_reconnect.cpp ../src/ir_camera/ir_camera.o ../src/ir_camera/thermal_source_supervisor.o ../src/ir_camera/video.o $(DE_COMMON)/de_databus/configFile.o $(DE_COMMON)/helpers/helpers.o $(DE_COMMON)/de_framebus/frame_bus_producer.o
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LIBS)

test_framebus_server: test_framebus_server.cpp ../src/ir_camera/framebus_server.hpp ../src/ir_camera/framebus_channel.hpp $(DE_COMMON)/de_framebus/frame_bus_producer.o
	$(CXX) $(CXXFLAGS) -o $@ test_framebus_server.cpp $(DE_COMMON)/de_framebus/frame_bus_producer.o -lpthread

DE_DATABUS_OBJS = $(DE_COMMON)/de_databus/cap_schema.o \
	$(DE_COMMON)/de_databus/configFile.o \
	$(DE_COMMON)/de_databus/de_cpu_aggregator.o \
	$(DE_COMMON)/de_databus/de_cpu_monitor.o \
	$(DE_COMMON)/de_databus/de_facade_base.o \
	$(DE_COMMON)/de_databus/de_message_parser_base.o \
	$(DE_COMMON)/de_databus/de_module.o \
	$(DE_COMMON)/de_databus/de_module_health.o \
	$(DE_COMMON)/de_databus/localConfigFile.o \
	$(DE_COMMON)/de_databus/udpClient.o \
	$(DE_COMMON)/de_databus/unixDgramClient.o

test_ir_fusion: test_ir_fusion.cpp ../src/ir_camera/ir_camera.o ../src/ir_camera/thermal_source_supervisor.o ../src/ir_camera/video.o ../src/ir_camera/ir_camera_andruav_message_parser_test.o $(DE_DATABUS_OBJS) $(DE_COMMON)/helpers/helpers.o $(DE_COMMON)/helpers/util_rpi.o $(DE_COMMON)/de_framebus/frame_bus_producer.o
	$(CXX) $(CXXFLAGS) -DUNIT_TEST -o $@ $^ $(LIBS) -lpthread

../src/ir_camera/ir_camera_andruav_message_parser_test.o: ../src/ir_camera/ir_camera_andruav_message_parser.cpp ../src/ir_camera/ir_camera_andruav_message_parser.hpp
	$(CXX) $(CXXFLAGS) -DUNIT_TEST -c $< -o $@

../src/ir_camera/ir_camera.o: ../src/ir_camera/ir_camera.cpp ../src/ir_camera/ir_camera.hpp ../src/ir_camera/thermal_source.hpp ../src/ir_camera/hotspot_detector.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

../src/ir_camera/thermal_source_supervisor.o: ../src/ir_camera/thermal_source_supervisor.cpp ../src/ir_camera/thermal_source.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(DE_COMMON)/de_framebus/frame_bus_producer.o: $(DE_COMMON)/de_framebus/frame_bus_producer.cpp $(DE_COMMON)/de_framebus/frame_bus_producer.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

../src/ir_camera/video.o: ../src/ir_camera/video.cpp ../src/ir_camera/video.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(DE_COMMON)/de_databus/configFile.o: $(DE_COMMON)/de_databus/configFile.cpp $(DE_COMMON)/de_databus/configFile.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

../src/ir_camera/ir_camera_sim.o: ../src/ir_camera/ir_camera_sim.cpp ../src/ir_camera/ir_camera_sim.hpp ../src/ir_camera/thermal_source.hpp
	$(CXX) $(CXXFLAGS) -DDE_SIM_BUILD=1 -c $< -o $@

$(DE_COMMON)/de_sim/%.o: $(DE_COMMON)/de_sim/%.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(DE_COMMON)/de_databus/%.o: $(DE_COMMON)/de_databus/%.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(DE_COMMON)/helpers/%.o: $(DE_COMMON)/helpers/%.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

test: $(TARGETS)
	./test_hotspot
	./test_ir_sim
	./test_thermal_reconnect
	./test_framebus_server
	./test_ir_fusion

clean:
	rm -f $(TARGETS) ../src/ir_camera/ir_camera_sim.o ../src/ir_camera/ir_camera.o \
		../src/ir_camera/thermal_source_supervisor.o ../src/ir_camera/video.o \
		../src/ir_camera/ir_camera_andruav_message_parser_test.o \
		$(DE_DATABUS_OBJS) $(DE_COMMON)/helpers/helpers.o \
		$(DE_COMMON)/helpers/util_rpi.o \
		$(DE_COMMON)/de_framebus/frame_bus_producer.o $(DE_SIM_OBJS)
