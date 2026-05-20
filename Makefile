CXX      = g++
SFML     = C:/SFML-3.1.0
CXXFLAGS = -std=c++17 -O2 -Wall -Iinclude -I$(SFML)/include
LDFLAGS  = -L$(SFML)/lib -lsfml-graphics -lsfml-window -lsfml-system
TARGET   = SmartTrafficControl
SRCS     = src/main.cpp src/Vehicle.cpp src/Intersection.cpp src/Simulation.cpp

all: $(SRCS)
	$(CXX) $(CXXFLAGS) -o $(TARGET) $(SRCS) $(LDFLAGS)

clean:
	del /Q $(TARGET).exe 2>NUL || rm -f $(TARGET)

.PHONY: all clean
