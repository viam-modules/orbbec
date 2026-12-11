# Detect OS
OS ?= $(shell uname -s | tr '[:upper:]' '[:lower:]')

ifeq ($(OS),Windows_NT)
    BIN_SUFFIX := .exe
  # Scripts for windows are written in powershell and
  #	we invoke a wrapper batch script with cmd
  # syntax, which calls powershell for us and explicitly sets the
  # exit status so we terminate make on error.
	SCRIPT_EXT := .bat
	SHELL := cmd
	SUBSHELL := cmd /C
	PATHSEP := \\
else
	SCRIPT_EXT = .sh
	BIN_SUFFIX :=
	SUBSHELL :=
	PATHSEP := /
endif

OUTPUT_NAME = orbbec-module$(BIN_SUFFIX)
BIN := build-conan/build/RelWithDebInfo/orbbec-module
TAG_VERSION?=latest

# macOS pins the toolchain viamconan's darwin binaries are built with, so its prebuilt packages
# match. Elsewhere the environment's default profile is used (the build images ship one).
ifeq ($(OS),darwin)
	CONAN_PROFILE ?= ./etc/conan/macos.profile
else
	CONAN_PROFILE ?= default
endif

# Set CLANG_TIDY=True (e.g. `make build CLANG_TIDY=True`) to run clang-tidy on the module as it
# builds. Any finding fails the build. Needs clang-tidy on the PATH.
CLANG_TIDY ?= False
export CLANG_TIDY

.PHONY: build lint setup conan-pkg integration-test-playback

build: $(BIN)

$(BIN): conanfile.py src/* bin/*
	$(SUBSHELL) bin$(PATHSEP)build$(SCRIPT_EXT)


clean:
	rm -rf packaging/appimages/deploy module.tar.gz

clean-all: clean
	rm -rf build-conan
	rm -rf venv
	rm -f orbbec-test-bin
	rm -f $(OUTPUT_NAME)

setup:
	$(SUBSHELL) bin$(PATHSEP)setup$(SCRIPT_EXT)

lint:
ifeq ($(OS),Windows_NT)
	@echo lint unsupported on windows
else
	./bin/run-clang-format.sh
endif

orbbec-test-bin:
	cd tests && \
	go test -c -o orbbec-test-bin ./ && \
	mv orbbec-test-bin ../

# Runs the integration tests against a recording of an Astra 2 instead of a camera. Needs a built
# module.tar.gz. The serial number and sensors are those of the recording, which is stored in
# Git LFS.
PLAYBACK_BAG ?= testdata/astra2_640x480_400x300_10fps.bag
PLAYBACK_SERIAL ?= AARX34100D0
PLAYBACK_SENSORS ?= {"color":{"width":640,"height":480,"format":"MJPG"},"depth":{"width":400,"height":300,"format":"Y16"}}
integration-test-playback:
	@test $$(wc -c < tests/$(PLAYBACK_BAG)) -gt 100000 || { echo "tests/$(PLAYBACK_BAG) is a Git LFS pointer, run: git lfs pull"; exit 1; }
	rm -rf build/playback-module && mkdir -p build/playback-module && tar xzf module.tar.gz -C build/playback-module
	cd tests && go test -v -timeout 5m ./ -args \
		-module ../build/playback-module/bin/orbbec-module \
		-serial_number $(PLAYBACK_SERIAL) \
		-playback_bag $(PLAYBACK_BAG) \
		-sensors '$(PLAYBACK_SENSORS)'

# Both the commands below need to source/activate the venv in the same line as the
# conan call because every line of a Makefile runs in a subshell
conan-pkg:
ifeq ($(OS),Windows_NT)
# no first run on windows, remove it from meta.json
	cmd /C powershell -Command "$$json = Get-Content 'meta.json' -Raw | ConvertFrom-Json; $$json.PSObject.Properties.Remove('first_run') | Out-Null; $$json | ConvertTo-Json -Depth 2 | Set-Content 'meta.json'"
	cmd /C "refreshenv && IF EXIST .\venv\Scripts\activate.bat call .\venv\Scripts\activate.bat && conan create . -o:a "viam-cpp-sdk/*:shared=False" -s:a build_type=Release -s:a compiler.cppstd=20 --build=missing"
else
	test -f ./venv/bin/activate && . ./venv/bin/activate; \
	conan create . \
	-pr:a $(CONAN_PROFILE) \
	-o:a "viam-cpp-sdk/*:shared=False" \
	-o "&:clang_tidy=$(CLANG_TIDY)" \
	-s:a build_type=Release \
	-s:a compiler.cppstd=20 \
	--build=missing
endif

module.tar.gz: conan-pkg meta.json
ifeq ($(OS),Windows_NT)
	cmd /C "refreshenv && IF EXIST .\venv\Scripts\activate.bat call .\venv\Scripts\activate.bat && conan install --requires=viam-orbbec/0.0.1 -o:a "viam-cpp-sdk/*:shared=False" -s:a build_type=Release -s:a compiler.cppstd=20 --lockfile-partial --deployer-package "^&" --envs-generation false"
else
	test -f ./venv/bin/activate && . ./venv/bin/activate; \
	conan install --requires=viam-orbbec/0.0.1 \
	-pr:a $(CONAN_PROFILE) \
	-o:a "viam-cpp-sdk/*:shared=False" \
	-s:a build_type=Release \
	-s:a compiler.cppstd=20 \
	--lockfile-partial \
	--deployer-package "&" \
	--envs-generation false
endif
