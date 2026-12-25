# Build the QuadRF packages and fill the apt repository.
#
#   make quadrf        packages from this source tree
#   make thirdparty    quadrf-openocd, qradiolink, mirrored KasmVNC, ttyd, Mesh, PhaseGaze, MIMO
#   make repo          publish everything in out/ into repo/
#   make serve         HTTP-serve the signed tree (maintainer testing)
#
# Build on the target architecture (a Pi 5, an arm64 builder or an arm64
# container). Cross builds are not set up.

TOP    := $(CURDIR)/..
OUT    ?= $(CURDIR)/out
SUITE  ?= trixie
PORT   ?= 8080

all: quadrf thirdparty

$(OUT):
	mkdir -p $(OUT)

quadrf: | $(OUT)
	@for pkg in $$(awk '/^Package: /{print $$2}' $(TOP)/debian/control); do \
		rm -f $(OUT)/$${pkg}_*.deb; \
	done
	cd $(TOP) && dpkg-buildpackage -b -uc -us
	mv $(TOP)/../quadrf*_$(shell dpkg-parsechangelog -l$(TOP)/debian/changelog -SVersion)_*.deb $(OUT)/
	mv $(TOP)/../quadrf_$(shell dpkg-parsechangelog -l$(TOP)/debian/changelog -SVersion)_*.buildinfo $(OUT)/ 2>/dev/null || true
	mv $(TOP)/../quadrf_$(shell dpkg-parsechangelog -l$(TOP)/debian/changelog -SVersion)_*.changes $(OUT)/ 2>/dev/null || true

thirdparty: openocd qradiolink kasmvnc ttyd mesh phasegaze mimo

openocd: | $(OUT)
	OUT=$(OUT) ./thirdparty/openocd/build.sh

qradiolink: | $(OUT)
	OUT=$(OUT) ./thirdparty/qradiolink/build.sh

kasmvnc: | $(OUT)
	OUT=$(OUT) ./thirdparty/fetch-kasmvnc.sh

ttyd: | $(OUT)
	OUT=$(OUT) ./thirdparty/ttyd/build.sh

mesh: | $(OUT)
	OUT=$(OUT) ./thirdparty/fetch-quadrf-mesh.sh

phasegaze: | $(OUT)
	OUT=$(OUT) ./thirdparty/fetch-quadrf-phasegaze.sh

mimo: | $(OUT)
	OUT=$(OUT) ./thirdparty/fetch-quadrf-mimo.sh

key:
	./repo/gen-key.sh
	./repo/export-key.sh

repo:
	SUITE=$(SUITE) OUT=$(OUT) CHANNEL=$(or $(CHANNEL),stable) REPO_DIR=$(or $(REPO_DIR),$(CURDIR)/repo) ALLOW_EMPTY=$(or $(ALLOW_EMPTY),0) CHECK_CHANGELOG=$(or $(CHECK_CHANGELOG),1) ./repo/publish.sh

serve: repo
	QUADRF_REPO_PORT=$(PORT) ./repo/serve.sh

clean:
	rm -rf $(OUT) thirdparty/openocd/work thirdparty/qradiolink/work thirdparty/ttyd/work

.PHONY: all quadrf thirdparty openocd qradiolink kasmvnc ttyd mesh phasegaze mimo key repo serve clean
