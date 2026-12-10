INCLUDE_INSTALL_PATH=/usr/local/include
LIBRARY_INSTALL_PATH=/usr/local/lib

LIBRARY_NAME=mpl

# Test build configuration
CXX      ?= c++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -O2
# -isystem: gli header di terze parti non devono generare warning
# Pacchetto pkg-config di OpenCV: la 5 di default, make OPENCV_PKG=opencv4 per la 4
OPENCV_PKG   ?= opencv5
OPENCV_CFLAGS = $(shell pkg-config --cflags $(OPENCV_PKG) | sed 's/-I/-isystem /g')
OPENCV_LIBS   = $(shell pkg-config --libs $(OPENCV_PKG))
OPENCV_LIBDIR = $(shell pkg-config --variable=libdir $(OPENCV_PKG))
EXAMPLE_SRC = src/main.cpp
TEST_SRC = tests/test_mpl.cpp
TEST_BIN = tests/test_mpl
TEST_BIN_ASAN = tests/test_mpl_asan
TEST_BIN_NO_OPENCV = tests/test_no_opencv
# la libreria usa include annidati <mpl/core/...>: creo una dir con un
# symlink "mpl -> include" cosi' i test compilano sul working-tree senza install
TEST_INC = tests/.inc

# Header degli backend opzionali (curl, ssh, fits), per check-backends e lint
BACKEND_DEFS   = -DMPL_WITH_CURL -DMPL_WITH_SSH -DMPL_WITH_FITS
BACKEND_CFLAGS = $(shell pkg-config --cflags libcurl libssh cfitsio | sed 's/-I/-isystem /g')

# Risolutori per check-solvers: dove sono installati IBM CPLEX e Gurobi
CPLEX_DIR  ?= /Applications/CPLEX_Studio
CPLEX_ARCH ?= $(notdir $(patsubst %/static_pic,%,$(firstword $(wildcard $(CPLEX_DIR)/cplex/lib/*/static_pic))))
GUROBI_DIR ?= $(lastword $(sort $(wildcard /Library/gurobi*/macos_universal2 /opt/gurobi*/linux64)))
GUROBI_LIB ?= $(patsubst lib%,%,$(basename $(notdir $(firstword $(filter-out %_light.dylib %_light.so, $(wildcard $(GUROBI_DIR)/lib/libgurobi[0-9]*.dylib $(GUROBI_DIR)/lib/libgurobi[0-9]*.so))))))
TEST_BIN_SOLVERS = tests/test_solvers

# Static analysis tools (make lint). Homebrew's LLVM keeps clang-tidy out of the
# PATH, so it is looked for there too; override with make CLANG_TIDY=... lint
CPPCHECK   ?= cppcheck
CLANG_TIDY ?= $(firstword $(shell command -v clang-tidy) $(wildcard /usr/local/opt/llvm/bin/clang-tidy /opt/homebrew/opt/llvm/bin/clang-tidy) clang-tidy)

# Homebrew's clang-tidy does not know where the macOS SDK is
ifeq ($(shell uname), Darwin)
    TIDY_SYSROOT = -isysroot $(shell xcrun --show-sdk-path)
endif

all: install

install:
	@rm -rf $(INCLUDE_INSTALL_PATH)/$(LIBRARY_NAME)
	@ln -s $(shell pwd)/include $(INCLUDE_INSTALL_PATH)/$(LIBRARY_NAME)

uninstall:
	@rm -rf $(INCLUDE_INSTALL_PATH)/$(LIBRARY_NAME)

# symlink tests/.inc/mpl -> include, usato da tutti i target di verifica
$(TEST_INC)/$(LIBRARY_NAME):
	@mkdir -p $(TEST_INC)
	@ln -sfn $(shell pwd)/include $(TEST_INC)/$(LIBRARY_NAME)

# Compile the example program against the working-tree headers (no install needed)
example: $(TEST_INC)/$(LIBRARY_NAME)
	@mkdir -p ~/bin
	$(CXX) $(CXXFLAGS) $(OPENCV_CFLAGS) -I$(TEST_INC) $(EXAMPLE_SRC) -o ~/bin/mpl $(OPENCV_LIBS) -Wl,-rpath,$(OPENCV_LIBDIR)
	@echo "Example built at ~/bin/mpl"

# Build and run the test suite against the working-tree headers
test: $(TEST_INC)/$(LIBRARY_NAME)
	$(CXX) $(CXXFLAGS) $(OPENCV_CFLAGS) -I$(TEST_INC) $(TEST_SRC) -o $(TEST_BIN) $(OPENCV_LIBS) -Wl,-rpath,$(OPENCV_LIBDIR)
	./$(TEST_BIN)

# Same suite under AddressSanitizer + UndefinedBehaviorSanitizer.
# detect_leaks=0: LeakSanitizer is not supported on macOS, and OpenCV keeps
# one-time allocations alive until exit anyway.
test_asan: $(TEST_INC)/$(LIBRARY_NAME)
	$(CXX) -std=c++17 -Wall -Wextra -g -O1 -fno-omit-frame-pointer -fsanitize=address,undefined $(OPENCV_CFLAGS) -I$(TEST_INC) $(TEST_SRC) -o $(TEST_BIN_ASAN) $(OPENCV_LIBS) -Wl,-rpath,$(OPENCV_LIBDIR)
	ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=print_stacktrace=1 ./$(TEST_BIN_ASAN)

# Verifica di sola compilazione dei backend opzionali (curl, ssh, fits):
# nessun link ne' esecuzione, servono solo gli header delle librerie
check-backends: $(TEST_INC)/$(LIBRARY_NAME)
	@printf '#include <mpl/mpl.hpp>\nint main(){return 0;}\n' > $(TEST_INC)/backends_tu.cpp
	$(CXX) $(CXXFLAGS) $(BACKEND_DEFS) $(OPENCV_CFLAGS) $(BACKEND_CFLAGS) -I$(TEST_INC) -fsyntax-only $(TEST_INC)/backends_tu.cpp
	@echo "backend opzionali: OK (solo compilazione)"

# Confronto fra i due risolutori: math/cplex.hpp e math/gurobi.hpp sugli stessi
# problemi. Servono IBM CPLEX e Gurobi installati e con licenza; i percorsi si
# cambiano con make CPLEX_DIR=... GUROBI_DIR=... GUROBI_LIB=... check-solvers
# -Wl,-w: la libreria statica di CPLEX fa emettere al linker di macOS un avviso
# per ognuno dei suoi oggetti ("no platform load command"), migliaia di righe
check-solvers: $(TEST_INC)/$(LIBRARY_NAME)
	$(CXX) $(CXXFLAGS) -DIL_STD -I$(TEST_INC) \
		-isystem $(CPLEX_DIR)/cplex/include -isystem $(CPLEX_DIR)/concert/include -isystem $(GUROBI_DIR)/include \
		tests/test_solvers.cpp -o $(TEST_BIN_SOLVERS) \
		-L$(CPLEX_DIR)/cplex/lib/$(CPLEX_ARCH)/static_pic -L$(CPLEX_DIR)/concert/lib/$(CPLEX_ARCH)/static_pic -lilocplex -lconcert -lcplex \
		-L$(GUROBI_DIR)/lib -l$(GUROBI_LIB) -Wl,-rpath,$(GUROBI_DIR)/lib -lm -lpthread -Wl,-w
	./$(TEST_BIN_SOLVERS)

# I moduli che non dipendono da OpenCV (tutto core/ tranne fits, piu' qualche
# header di math/ e vision/) devono compilare e funzionare senza i suoi
# header: qui il percorso di include di OpenCV non viene passato
check-no-opencv: $(TEST_INC)/$(LIBRARY_NAME)
	$(CXX) $(CXXFLAGS) -I$(TEST_INC) tests/test_no_opencv.cpp -o $(TEST_BIN_NO_OPENCV)
	./$(TEST_BIN_NO_OPENCV)

# Static analysis of the library, the example and the test: cppcheck on every
# header, then clang-tidy with the checks of .clang-tidy (through the two
# programs, since the library is header-only), with the curl/ssh/fits backends enabled. Any
# finding is an error. Needs cppcheck and clang-tidy (brew install cppcheck llvm)
# and the libcurl/libssh/cfitsio headers. math/cplex.hpp and math/solver.hpp are left out:
# they need a solver (they are built by check-solvers). useInitializationList is suppressed because assigning the members
# in the constructor body is the style of the library.
lint: $(TEST_INC)/$(LIBRARY_NAME)
	$(CPPCHECK) --std=c++17 --language=c++ --enable=warning,performance,portability --quiet --error-exitcode=1 --inline-suppr \
		$(BACKEND_DEFS) --suppress=missingIncludeSystem --suppress=missingInclude --suppress=useInitializationList \
		$(filter-out %/cplex.hpp %/solver.hpp, $(wildcard include/*/*.hpp)) $(EXAMPLE_SRC) $(TEST_SRC)
	$(CLANG_TIDY) --quiet --warnings-as-errors='*' $(TEST_SRC) $(EXAMPLE_SRC) -- -std=c++17 $(TIDY_SYSROOT) $(BACKEND_DEFS) $(OPENCV_CFLAGS) $(BACKEND_CFLAGS) -I$(TEST_INC)
	@echo "LINT OK"

clean:
	@rm -rf $(TEST_BIN) $(TEST_BIN_ASAN) $(TEST_BIN_ASAN).dSYM $(TEST_BIN_NO_OPENCV) $(TEST_BIN_SOLVERS) $(TEST_INC)

.PHONY: all install uninstall example test test_asan check-backends check-no-opencv check-solvers lint clean
