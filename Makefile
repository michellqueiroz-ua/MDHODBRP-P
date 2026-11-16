# Compiler and flags
CXX = g++
CXXFLAGS = -fopenmp -mcmodel=large -std=c++17 -O2 -Wall -Wextra

# Include paths
INCLUDES = 

# Library paths and libraries
LDFLAGS = 
LDLIBS = 

# Source and target
SRC = odbrp-parallel.cpp
OBJ = $(SRC:.cpp=.o)
TARGET = a.out

all: $(TARGET)

$(TARGET): $(OBJ)
	$(CXX) $(CXXFLAGS) $(OBJ) -o $@ $(LDFLAGS) $(LDLIBS)

%.o: %.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

clean:
	rm -f $(TARGET) $(OBJ)
