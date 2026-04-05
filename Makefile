CXX = g++
CXXFLAGS = -std=c++17 -O2 -Wall $(shell sdl2-config --cflags)
LDFLAGS = $(shell sdl2-config --libs)
TARGET = gravity_sim

all: $(TARGET)

$(TARGET): gravity_sim.cpp
	$(CXX) $(CXXFLAGS) -o $(TARGET) gravity_sim.cpp $(LDFLAGS)

clean:
	rm -f $(TARGET)

run: $(TARGET)
	./$(TARGET)

.PHONY: all clean run
