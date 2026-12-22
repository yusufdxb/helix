# HELIX development targets
.PHONY: test test-sim build clean install-hooks

# Disable pytest plugin autoload to avoid the broken anyio/pytest-asyncio combo
# at <site-packages>/anyio/pytest_plugin.py
# which fails with `No module named '_pytest.scope'` on pytest 6.2.5.
export PYTEST_DISABLE_PLUGIN_AUTOLOAD := 1

build:
	colcon build --cmake-clean-cache

test:
	colcon test --pytest-args -v
	colcon test-result --verbose

test-sim:
	@echo "REQUIREMENT: Isaac Sim must be running with the go2_ros2_bridge (see docs/)"
	python3 -m pytest tests/sim_integration/ -v -s

clean:
	rm -rf build install log

# Copies the hook so that other hooks in the same directory keep working.
install-hooks:
	@hook="$$(git rev-parse --git-path hooks)/pre-commit"; \
	if [ -e "$$hook" ] && ! cmp -s scripts/git-hooks/pre-commit "$$hook"; then \
		echo "$$hook already exists; add scripts/git-hooks/pre-commit to it by hand"; exit 1; \
	fi; \
	mkdir -p "$$(dirname "$$hook")" && cp scripts/git-hooks/pre-commit "$$hook" && echo "installed $$hook"
