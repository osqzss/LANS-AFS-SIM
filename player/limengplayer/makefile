CXX = g++
TARGET = limengplayer
SRC = limengplayer.cpp

CXXFLAGS = -O2 -Wall -Wextra -std=c++17 $(shell pkg-config --cflags limesuiteng)
LIBS = $(shell pkg-config --libs limesuiteng) -lpthread

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(SRC)
	$(CXX) $(CXXFLAGS) $(SRC) $(LIBS) -o $(TARGET)

clean:
	rm -f $(TARGET)
