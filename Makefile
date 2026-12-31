# The commands of this repository. `make` alone shows them. First: source install/setup.bash

# Only these three lines differ between the repositories
PACKAGES := xsens_mvn_client_ros2
CPP_PACKAGE := xsens_mvn_client_ros2
CODE := .

# The workspace that is sourced. Another one: make test WS=~/my_ws
WS ?= $(abspath $(firstword $(subst :, ,$(COLCON_PREFIX_PATH)))/..)
# More options for cmake
CMAKE_ARGS ?=
JOBS ?= $(shell nproc)
FILES := $(shell find $(CODE)/include $(CODE)/src $(CODE)/test -name '*.hpp' -o -name '*.cpp')

.PHONY: help build test format check-format cppcheck tidy check workspace

help:  ## show this list
	@grep -hE '^[a-z-]+:.*##' $(MAKEFILE_LIST) | sed 's/:.*##/\t/' | expand -t 20

workspace:
	@test -d $(WS)/src || { echo "No workspace: source its install/setup.bash, or add WS=<folder>"; exit 1; }

build: workspace  ## build this repository in the workspace
	cd $(WS) && colcon build --packages-select $(PACKAGES) \
	  --cmake-args -DBUILD_TESTING=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON $(CMAKE_ARGS)

test: build  ## run the tests that need no device
	cd $(WS) && colcon test --packages-select $(CPP_PACKAGE)
	cd $(WS) && colcon test-result --test-result-base build/$(CPP_PACKAGE) --verbose

format:  ## correct the format
	clang-format -i $(FILES)

check-format:  ## look at the format, change nothing
	clang-format --dry-run --Werror $(FILES)

# Without the two macros of ROS, cppcheck leaves out a file that uses them, and does not say it
cppcheck:  ## look for bugs, quick
	cppcheck --quiet --error-exitcode=1 --std=c++17 --language=c++ --library=googletest \
	  --enable=warning,performance,portability --inline-suppr --suppress=missingIncludeSystem \
	  '-DPLUGINLIB_EXPORT_CLASS(...)=' '-DRCLCPP_COMPONENTS_REGISTER_NODE(...)=' \
	  $(filter %.cpp,$(FILES))

tidy: workspace  ## look for deeper bugs and wrong names, slow. First: make build
	run-clang-tidy -p $(WS)/build/$(CPP_PACKAGE) -quiet -j $(JOBS) '^(?!.*/test/).*/$(CPP_PACKAGE)/src/'

check: check-format cppcheck test  ## everything quick: before a push
