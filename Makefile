.PHONY: test synth synth-gowin flash clean

PYTHON ?= $(shell [ -x .venv/bin/python ] && echo .venv/bin/python || echo python3)
PYTEST ?= $(shell [ -x .venv/bin/pytest ] && echo .venv/bin/pytest || echo pytest)
BITSTREAM := build/tang20k_fpv_vrx.fs

test:
	$(PYTEST) -v

synth:
	bash scripts/build_oss.sh

synth-gowin:
	gw_sh scripts/build_gowin.tcl

flash: $(BITSTREAM)
	openFPGALoader -b tangprimer20k $(BITSTREAM)

clean:
	rm -rf build sim_build .pytest_cache results.xml
