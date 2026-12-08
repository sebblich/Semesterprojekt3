# Compiler and AVR utility tools
CXX = avr-g++
OBJCOPY = avr-objcopy
SIZE = avr-size

# Target microcontroller and clock frequency
MCU = atmega328pb
F_CPU = 8000000UL

# Compiler flags
CXXFLAGS = -mmcu=$(MCU)
CXXFLAGS += -DF_CPU=$(F_CPU)
CXXFLAGS += -Wall
CXXFLAGS += -Wextra
CXXFLAGS += -Os
CXXFLAGS += -std=c++11
CXXFLAGS += -Iinclude

# Output filename
TARGET = firmware

# Automatically find all .cpp files in src/
SRC = $(wildcard src/*.cpp)
OBJ = $(patsubst src/%.cpp,build/%.o,$(SRC))

.PHONY: all clean

all: build/$(TARGET).hex

# Create build/ if it does not exist
build:
	mkdir -p build

# Convert ELF file to Intel HEX format
build/$(TARGET).hex: build/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

# Link object files and display memory usage
build/$(TARGET).elf: $(OBJ) | build
	$(CXX) $(CXXFLAGS) $^ -o $@
	$(SIZE) $@

# Compile each .cpp file into an object file
build/%.o: src/%.cpp | build
	$(CXX) $(CXXFLAGS) -c $< -o $@

# Remove generated build artifacts
clean:
	rm -f build/*
