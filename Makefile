# XSAI owns the Mill dependency graph. Run these targets from XSAI/EVU.
.PHONY: help host compile test rtl rvv-rtl soc-rtl

help:
	@echo 'compile  Compile EVU with its XSAI host'
	@echo 'test     Run the EVU module suites (e.g. make test SUITE=evu.EvuCommandTableSpec)'
	@echo 'rvv-rtl  Export the small-core EvuRvvTop to XSAI/build/evu-rvv/rtl'
	@echo 'rtl      Export packed EvuAreaTop to XSAI/build/evu-area/rtl'
	@echo 'soc-rtl  Export packed XSTop to XSAI/build/evu-soc/rtl'

host:
	@test ../EVU -ef . && test -f ../build.sc && test -d ../yunsuan/src || \
	  { echo 'Use the EVU checkout at XSAI/EVU after running make init in XSAI.' >&2; exit 1; }

compile: host
	cd .. && mill -i xiangshan.compile

SUITE ?= evu.*Spec
test: host
	cd .. && mill -i xiangshan.test.testOnly '$(SUITE)'

rtl: host
	cd .. && mill -i xiangshan.runMain xiangshan.evu.area.EvuAreaMain --packed \
	  --target-dir '$(abspath ../build/evu-area/rtl)'

rvv-rtl: host
	cd .. && mill -i xiangshan.runMain xiangshan.evu.area.EvuRvvMain \
	  --target-dir '$(abspath ../build/evu-rvv/rtl)'

# Force regeneration even when a previous configuration has a newer timestamp.
soc-rtl: host
	$(MAKE) -C .. -W EVU/src/EvuTop.scala verilog NOOP_HOME='$(abspath ..)' BUILD_DIR=./build/evu-soc \
	  CONFIG=PackedE4M3ExternalVectorMatrixConfig NUM_CORES=1 ACCELERATOR_CDC_ENABLE=0
