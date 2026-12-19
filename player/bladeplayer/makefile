CXX = g++
TARGET = bladeplayer
SRC = bladeplayer.cpp

CXXFLAGS = -O2 -Wall -Wextra -std=c++17 $(shell pkg-config --cflags libbladeRF)
LIBS = $(shell pkg-config --libs libbladeRF) -lpthread

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(SRC)
	$(CXX) $(CXXFLAGS) $(SRC) $(LIBS) -o $(TARGET)

clean:
	rm -f $(TARGET)
