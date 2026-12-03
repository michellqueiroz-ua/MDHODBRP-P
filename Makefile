# Compiler and flags
CXX = g++
CXXFLAGS = -fopenmp -std=c++17 -O2 -Wall -Wextra
LEGACY_CXXFLAGS = -fopenmp -mcmodel=large -std=c++17 -O2 -Wall -Wextra

STATIC_SRC = mdodbrp_static.cpp
STATIC_TARGET = mdodbrp_static

LEGACY_SRC = odbrp-parallel.cpp
LEGACY_TARGET = a.out

all: $(STATIC_TARGET)

$(STATIC_TARGET): $(STATIC_SRC)
	$(CXX) $(CXXFLAGS) $(STATIC_SRC) -o $(STATIC_TARGET)

legacy: $(LEGACY_SRC)
	$(CXX) $(LEGACY_CXXFLAGS) $(LEGACY_SRC) -o $(LEGACY_TARGET)

test: $(STATIC_TARGET)
	python -m unittest tests.test_mdodbrp_static -v
	python -m unittest discover -s model -p "test_*.py" -v

clean:
	rm -f $(STATIC_TARGET) $(STATIC_TARGET).exe $(LEGACY_TARGET) *.o

.PHONY: all legacy test clean
