# Wraps the canonical build, test and CI-check commands. Run `make help`.

BUILD_DIR      ?= build
CORE_BUILD_DIR ?= build-core
PYTHON         ?= python3
# ROS 2 Jazzy's binary packages are built for the system interpreter.
ROS_PYTHON     ?= /usr/bin/python3

.DEFAULT_GOAL := help

.PHONY: help build test pytest check dep-lint licence-scan version-check \
        conformance core-only demo bridge banner figures clean

help: ## List available targets
	@grep -E '^[a-z-]+:.*##' $(MAKEFILE_LIST) | \
	  awk 'BEGIN {FS = ":.*## "} {printf "  %-14s %s\n", $$1, $$2}'

build: ## Configure and build with the Python bindings (in-place extension)
	cmake -S . -B $(BUILD_DIR) -DSLIPX_BUILD_PYTHON=ON
	cmake --build $(BUILD_DIR) -j

test: build ## Run the C++ test suite
	ctest --test-dir $(BUILD_DIR) --output-on-failure

pytest: build ## Run the Python test suite (sink tests skip without extras)
	$(PYTHON) -m pytest

check: dep-lint licence-scan version-check conformance core-only ## The five CI checks a test suite does not cover

dep-lint: ## Dependency direction
	$(PYTHON) tools/dep_lint.py

licence-scan: ## Apache-2.0, no copyleft, extras cross-check
	$(PYTHON) tools/licence_scan.py

version-check: ## The version, in four places
	$(PYTHON) tools/version_check.py

conformance: build ## Trajectory hashes against the reference rows for this build
	$(PYTHON) tools/check_conformance.py --build-dir $(BUILD_DIR)

core-only: ## The core must configure and build alone
	cmake -S . -B $(CORE_BUILD_DIR) -DSLIPX_CORE_ONLY=ON
	cmake --build $(CORE_BUILD_DIR) -j

demo: ## Watch twenty cars race in RViz (ROS 2 Jazzy, after `make build`; works offline)
	@ls src/bindings/slipx/slipx/_slipx*.so >/dev/null 2>&1 || \
	  { echo "error: the Python extension is not built; run 'make build' first" >&2; exit 1; }
	PYTHON=$(ROS_PYTHON) bash examples/ros/watch_a_race.sh

bridge: ## One car on paddock_gp, waiting for your stack on /car_0/ (ROS 2 Jazzy; BRIDGE_ARGS adds flags)
	@ls src/bindings/slipx/slipx/_slipx*.so >/dev/null 2>&1 || \
	  { echo "error: the Python extension is not built; run 'make build' first" >&2; exit 1; }
	bash -c 'source /opt/ros/$${ROS_DISTRO:-jazzy}/setup.bash && \
	  PYTHONPATH=$(CURDIR)/src/bindings/slipx:$(CURDIR)/src/core/slipx_schema:$(CURDIR)/src/integration/slipx_ros:$$PYTHONPATH \
	  exec $(ROS_PYTHON) -m slipx_ros.bridge --track examples/tracks/paddock_gp \
	  --car examples/cars/reference_1_10 --out runs/bridge $(BRIDGE_ARGS)'

banner: ## Re-record the README banner (needs ROS 2, rviz2, an X display and ffmpeg)
	bash docs/assets/record_banner.sh

figures: ## Regenerate the tutorial figures (needs a built slipx)
	$(PYTHON) docs/racing/assets/make_figures.py

clean: ## Remove build trees
	rm -rf $(BUILD_DIR) $(CORE_BUILD_DIR)
