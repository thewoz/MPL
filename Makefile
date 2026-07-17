INCLUDE_INSTALL_PATH=/usr/local/include
LIBRARY_INSTALL_PATH=/usr/local/lib

LIBRARY_NAME=mpl

# Test build configuration
CXX      ?= c++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -O2
OPENCV_CFLAGS = $(shell pkg-config --cflags opencv4)
OPENCV_LIBS   = $(shell pkg-config --libs opencv4)
OPENCV_LIBDIR = $(shell pkg-config --variable=libdir opencv4)
TEST_SRC = tests/test_mpl.cpp
TEST_BIN = tests/test_mpl
# la libreria usa include annidati <mpl/core/...>: creo una dir con un
# symlink "mpl -> include" cosi' i test compilano sul working-tree senza install
TEST_INC = tests/.inc

all: install

install:
	@rm -rf $(INCLUDE_INSTALL_PATH)/$(LIBRARY_NAME)
	@ln -s $(shell pwd)/include $(INCLUDE_INSTALL_PATH)/$(LIBRARY_NAME)

uninstall:
	@rm -rf $(INCLUDE_INSTALL_PATH)/$(LIBRARY_NAME)

# Build and run the smoke-test suite against the working-tree headers
test:
	@mkdir -p $(TEST_INC)
	@ln -sfn $(shell pwd)/include $(TEST_INC)/$(LIBRARY_NAME)
	$(CXX) $(CXXFLAGS) $(OPENCV_CFLAGS) -I$(TEST_INC) $(TEST_SRC) -o $(TEST_BIN) $(OPENCV_LIBS) -Wl,-rpath,$(OPENCV_LIBDIR)
	./$(TEST_BIN)

clean:
	@rm -rf $(TEST_BIN) $(TEST_INC)

# Verifica di sola compilazione dei backend opzionali (curl, ssh, fits):
# nessun link ne' esecuzione, servono solo gli header delle librerie
BACKEND_CFLAGS = $(shell pkg-config --cflags libcurl libssh cfitsio)
check-backends:
	@mkdir -p $(TEST_INC)
	@ln -sfn $(shell pwd)/include $(TEST_INC)/$(LIBRARY_NAME)
	@printf '#define MPL_WITH_CURL\n#define MPL_WITH_SSH\n#define MPL_WITH_FITS\n#include <mpl/mpl.hpp>\nint main(){return 0;}\n' > $(TEST_INC)/backends_tu.cpp
	$(CXX) $(CXXFLAGS) $(OPENCV_CFLAGS) $(BACKEND_CFLAGS) -I$(TEST_INC) -fsyntax-only $(TEST_INC)/backends_tu.cpp
	@echo "backend opzionali: OK (solo compilazione)"

.PHONY: all install uninstall test clean check-backends
