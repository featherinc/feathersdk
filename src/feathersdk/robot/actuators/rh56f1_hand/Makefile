# Makefile for RH56F1 EtherCAT Hand Controller

# Compiler and flags
CXX = g++
CXXFLAGS = -std=c++11 -Wall -Wextra -O3 -fPIC -pthread
LDFLAGS = -shared -pthread

# EtherCAT library (IgH EtherCAT Master)
ETHERCAT_LIBS = -lethercat
ETHERCAT_CFLAGS = 

# Target library
TARGET = librh56f1.so

# Source files
SOURCES = rh56f1_wrapper.cpp
HEADERS = rh56f1_wrapper.h

# Object files
OBJECTS = $(SOURCES:.cpp=.o)

# Default target - build the library
all: $(TARGET)

# Build the library
$(TARGET): $(OBJECTS)
	@echo "Building $@..."
	$(CXX) $(LDFLAGS) -o $@ $(OBJECTS) $(ETHERCAT_LIBS)
	@echo "Build complete: $@"

# Compile source files
%.o: %.cpp $(HEADERS)
	@echo "Compiling $<..."
	$(CXX) $(CXXFLAGS) $(ETHERCAT_CFLAGS) -c $< -o $@

# Clean build artifacts
clean:
	@echo "Cleaning build artifacts..."
	rm -f $(OBJECTS) $(TARGET)
	@echo "Clean complete"

# Install library to system (requires sudo)
install: $(TARGET)
	@echo "Installing library to /usr/local/lib..."
	sudo cp $(TARGET) /usr/local/lib/
	sudo ldconfig
	@echo "Install complete"

# Uninstall library from system (requires sudo)
uninstall:
	@echo "Uninstalling library from /usr/local/lib..."
	sudo rm -f /usr/local/lib/$(TARGET)
	sudo ldconfig
	@echo "Uninstall complete"

# Test compilation (compile but don't link)
test-compile: $(OBJECTS)
	@echo "Test compilation successful"

# Help target
help:
	@echo "RH56F1 EtherCAT Hand Controller - Makefile"
	@echo ""
	@echo "Targets:"
	@echo "  all          - Build the library (default)"
	@echo "  clean        - Remove build artifacts"
	@echo "  install      - Install library to /usr/local/lib (requires sudo)"
	@echo "  uninstall    - Uninstall library from /usr/local/lib (requires sudo)"
	@echo "  test-compile - Test compilation without linking"
	@echo "  help         - Show this help message"
	@echo ""
	@echo "Library:"
	@echo "  librh56f1.so - RH56F1 hand controller library"
	@echo ""
	@echo "Requirements:"
	@echo "  - IgH EtherCAT Master library (libethercat)"
	@echo "  - g++ compiler with C++11 support"
	@echo "  - pthread library"
	@echo ""
	@echo "Usage:"
	@echo "  make           # Build the library"
	@echo "  make clean     # Clean build"
	@echo "  make install   # Install to system"

.PHONY: all clean install uninstall test-compile help
