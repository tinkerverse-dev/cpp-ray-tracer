CXX ?= c++
CXXFLAGS ?= -std=c++20 -Wall -Wextra -Werror -O2 -pthread -Iinclude
SAN_CXXFLAGS ?= -std=c++20 -Wall -Wextra -Werror -g -O1 -pthread -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude

CORE_SRCS = src/bvh.cpp src/renderer.cpp
BIN_SRCS = $(CORE_SRCS) src/main.cpp
TEST_SRCS = $(CORE_SRCS) tests/test_main.cpp

.PHONY: all test sanitize clean

all: build/ray_tracer

build/ray_tracer: $(BIN_SRCS) include/raytracer.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(BIN_SRCS) -o build/ray_tracer

test: $(TEST_SRCS) include/raytracer.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(TEST_SRCS) -o build/test_raytracer
	./build/test_raytracer

sanitize: $(TEST_SRCS) include/raytracer.hpp
	@mkdir -p build
	$(CXX) $(SAN_CXXFLAGS) $(TEST_SRCS) -o build/test_raytracer_san
	./build/test_raytracer_san

clean:
	rm -rf build *.o *.dSYM *.ppm *.bmp
