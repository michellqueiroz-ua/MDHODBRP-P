# Define Gurobi directory
GUROBI_HOME := $(shell echo $$GUROBI_HOME)
# Include directory for Gurobi
GUROBI_INCLUDE := $(GUROBI_HOME)/include


# Library directory for Gurobi
#GUROBI_LIB := -L$(GUROBI_HOME)/lib -lgurobi_c++ -lgurobi120
GUROBI_LIB := -L$(GUROBI_HOME)/lib -lgurobi120 -lgurobi_c++
# Compiler
CXX = g++

# Compiler flags
CXXFLAGS = -std=c++11 -O2 -Wall -Wextra -I$(GUROBI_INCLUDE)

LDFLAGS += -Wl,--no-relax -Wl,-rpath,$(GUROBI_HOME)/lib

# Target executable name
TARGET = model_v2

# Source files
SRC = MDHODBRP_model_v2.cpp

# Object files
OBJ = $(SRC:.cpp=.o)

# Make rule for the target
$(TARGET): $(OBJ)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(GUROBI_LIB) $(LDFLAGS)

# Clean rule
clean:
	rm -f *.o $(TARGET)

# Phony targets
.PHONY: clean